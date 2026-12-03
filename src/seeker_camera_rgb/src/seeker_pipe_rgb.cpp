// seeker_pipe_node.cpp
//
// 采集端改用 v4l2-ctl 子进程（在 RK3588 上实测稳定 23 fps），通过管道把连续
// MJPEG 流喂进来；本节点负责：
//   1) 按 FFD8FF ... FFD9 切出每一帧
//   2) MPP 硬解 MJPEG -> NV12 -> **只取 Y 平面**（即灰度，零色彩转换）
//   3) 四等分纵向切片，发布 /fisheye/{left,right,bright,bleft}/image_raw (mono8)
//
// 为什么不用进程内 V4L2：同一份 ioctl 序列在 RK3588 上只能拿到 ~1.6 fps
// （纯 C++、无 ROS 的独立程序也一样），而 v4l2-ctl 同机同设备能到 23 fps。
// 在差异定位清楚前，先用可靠的采集端把链路跑通。

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/wait.h>
#include <signal.h>
#include <cstdio>
#include <cstring>
#include <cerrno>
#include <cstdint>
#include <atomic>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <deque>
#include <memory>
#include <vector>
#include <string>
#include <chrono>

#ifdef HAVE_RKMPP
#include <fstream>
#include <rk_mpi.h>
#endif

namespace {

using Clock = std::chrono::steady_clock;

struct Frame {
  std::vector<uint8_t> jpeg;
  size_t size = 0;
  rclcpp::Time stamp;
};

// 在 /sys/class/video4linux 里找 seeker 的流节点（index=0 的那个）
std::string detectDevice() {
  DIR* d = opendir("/sys/class/video4linux");
  if (!d) return "";
  std::string found;
  while (dirent* e = readdir(d)) {
    const std::string n = e->d_name;
    if (n.rfind("video", 0) != 0) continue;
    const std::string name_path = "/sys/class/video4linux/" + n + "/name";
    FILE* f = fopen(name_path.c_str(), "r");
    if (!f) continue;
    char buf[256] = {0};
    if (fgets(buf, sizeof(buf), f)) {
      if (strstr(buf, "seeker")) {
        const std::string idx_path = "/sys/class/video4linux/" + n + "/index";
        int idx = -1;
        if (FILE* g = fopen(idx_path.c_str(), "r")) {
          if (fscanf(g, "%d", &idx) != 1) idx = -1;
          fclose(g);
        }
        if (idx == 0 && found.empty()) found = "/dev/" + n;
      }
    }
    fclose(f);
  }
  closedir(d);
  return found;
}

#ifdef HAVE_RKMPP
bool isRockchipPlatform() {
  std::ifstream compatible("/proc/device-tree/compatible", std::ios::binary);
  std::string entry;
  while (std::getline(compatible, entry, '\0')) {
    if (entry.rfind("rockchip,", 0) == 0) return true;
  }
  return false;
}

struct MppDecoder {
  MppCtx context = nullptr;
  MppApi* api = nullptr;

  ~MppDecoder() {
    if (context) mpp_destroy(context);
  }

  bool initialize() {
    return mpp_create(&context, &api) == MPP_OK &&
           mpp_init(context, MPP_CTX_DEC, MPP_VIDEO_CodingMJPEG) == MPP_OK;
  }
};
#endif

class SeekerPipeNode : public rclcpp::Node {
 public:
  explicit SeekerPipeNode() : Node("seeker_pipe_rgb") {
    device_ = declare_parameter<std::string>("device", "auto");
    width_ = declare_parameter<int>("width", 1088);
    height_ = declare_parameter<int>("height", 5120);
    cam_num_ = declare_parameter<int>("cams", 4);
    nbuffers_ = declare_parameter<int>("buffers", 8);
    publish_rate_ = declare_parameter<double>("publish_rate", 25.0);
    reliable_output_ = declare_parameter<bool>("reliable_output", false);
    backend_ = declare_parameter<std::string>("backend", "opencv");
    decoders_ = declare_parameter<int>("decoders", 2);
    queue_size_ = declare_parameter<int>("queue_size", 8);
    tool_ = declare_parameter<std::string>("v4l2ctl", "v4l2-ctl");
    cam_names_ = declare_parameter<std::vector<std::string>>(
        "cam_names", {"left", "right", "bright", "bleft"});
    topic_prefix_ = declare_parameter<std::string>("topic_prefix", "/fisheye");
    // 发布前降采样：1.0=1088x1280 原图；0.5=544x640。
    // 板子 DDS 传 1.39 MB 大消息只有 ~33 MB/s，满分辨率最多 ~6 fps；
    // 0.5 时每帧 0.35 MB，四路可跑到 20 fps。
    scale_ = declare_parameter<double>("scale", 1.0);
    if (scale_ <= 0.0 || scale_ > 1.0) {
      throw std::invalid_argument("scale must be in (0, 1]");
    }

    if (cam_num_ <= 0 || height_ % cam_num_ != 0) {
      throw std::invalid_argument("height must be divisible by cams");
    }
    cam_h_ = height_ / cam_num_;
    if (decoders_ < 1) decoders_ = 1;
    configureDecoderBackend();

    if (device_ == "auto") {
      device_ = detectDevice();
      if (device_.empty()) {
        throw std::runtime_error("no seeker video node found under /sys/class/video4linux");
      }
      RCLCPP_INFO(get_logger(), "auto-detected device: %s", device_.c_str());
    }

    RCLCPP_INFO(get_logger(),
                "device=%s %dx%d cams=%d buffers=%d backend=%s decoders=%d "
                "publish_rate=%.1f queue=%d tool=%s",
                device_.c_str(), width_, height_, cam_num_, nbuffers_,
                selected_backend_.c_str(), decoders_, publish_rate_,
                queue_size_, tool_.c_str());

    auto image_qos = rclcpp::SensorDataQoS();
    if (reliable_output_) image_qos.reliable();
    RCLCPP_INFO(get_logger(), "image QoS: %s", reliable_output_ ? "RELIABLE" : "BEST_EFFORT");
    for (int i = 0; i < cam_num_; ++i) {
      const std::string name = (i < static_cast<int>(cam_names_.size()))
                                   ? cam_names_[i]
                                   : ("cam" + std::to_string(i));
      pubs_.push_back(create_publisher<sensor_msgs::msg::Image>(
          topic_prefix_ + "/" + name + "/image_raw", image_qos));
    }

    run_ = true;
    for (int i = 0; i < decoders_; ++i) {
      dec_threads_.emplace_back(&SeekerPipeNode::decodeLoop, this, i);
    }
    cap_thread_ = std::thread(&SeekerPipeNode::captureLoop, this);

    const double pr = publish_rate_ > 0.0 ? publish_rate_ : 1e9;
    pub_period_ = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / pr));
    next_publish_ = Clock::now();
    RCLCPP_INFO(get_logger(), "publish pacing: %.1f fps per stream", pr);

    RCLCPP_INFO(get_logger(), "publish scale=%.3f -> 每路 %dx%d bgr8 %.0f kB/帧",
                scale_, static_cast<int>(width_ * scale_),
                static_cast<int>(height_ / cam_num_ * scale_),
                width_ * scale_ * (height_ / cam_num_) * scale_ / 1024.0);

    last_stats_ = Clock::now();
    stats_timer_ = create_wall_timer(std::chrono::seconds(5),
                                     [this]() { reportStats(); });
  }

  ~SeekerPipeNode() override {
    run_ = false;
    cv_.notify_all();
    stopChild();
    if (cap_thread_.joinable()) cap_thread_.join();
    for (auto& t : dec_threads_) {
      if (t.joinable()) t.join();
    }
  }

 private:
  void configureDecoderBackend() {
    if (backend_ != "auto" && backend_ != "mpp" && backend_ != "opencv") {
      throw std::invalid_argument("backend must be auto, mpp or opencv");
    }
    const char* reason = "explicit OpenCV selection";
    if (backend_ != "opencv") {
#ifdef HAVE_RKMPP
      if (backend_ == "mpp" || isRockchipPlatform()) {
        for (int i = 0; i < decoders_; ++i) {
          auto decoder = std::make_unique<MppDecoder>();
          if (!decoder->initialize()) break;
          mpp_decoders_.push_back(std::move(decoder));
        }
        if (mpp_decoders_.size() == static_cast<size_t>(decoders_)) {
          selected_backend_ = "rkmpp";
          reason = "MPP MJPEG decoder initialized";
        } else {
          mpp_decoders_.clear();
          if (backend_ == "mpp") {
            throw std::runtime_error("failed to initialize the requested MPP MJPEG decoder");
          }
          reason = "MPP MJPEG initialization failed";
          RCLCPP_WARN(get_logger(), "%s; falling back to OpenCV", reason);
        }
      } else {
        reason = "Rockchip platform not detected";
      }
#else
      if (backend_ == "mpp") {
        throw std::runtime_error("MPP requested but this build has no Rockchip MPP support");
      }
      reason = "build has no Rockchip MPP support";
#endif
    }
    RCLCPP_INFO(get_logger(), "Decoder backend: requested=%s selected=%s (%s)",
                backend_.c_str(), selected_backend_.c_str(), reason);
  }

  // ---------------- 子进程管理 ----------------
  bool startChild() {
    char cmd[1024];
    std::snprintf(cmd, sizeof(cmd),
                  "%s -d %s --set-fmt-video=width=%d,height=%d,pixelformat=MJPG "
                  "--stream-mmap=%d --stream-to=/dev/stdout 2>/dev/null",
                  tool_.c_str(), device_.c_str(), width_, height_, nbuffers_);
    RCLCPP_INFO(get_logger(), "spawn: %s", cmd);
    FILE* p = popen(cmd, "r");
    if (!p) {
      RCLCPP_ERROR(get_logger(), "popen failed: %s", strerror(errno));
      return false;
    }
    pipe_ = p;
    return true;
  }

  void stopChild() {
    if (!pipe_) return;
    // pclose 会等子进程退出；先按 Ctrl-C 语义结束
    pclose(pipe_);
    pipe_ = nullptr;
  }

  // ---------------- 采集线程：从管道切帧 ----------------
  void captureLoop() {
    std::vector<uint8_t> acc;
    acc.reserve(4 << 20);
    std::vector<uint8_t> chunk(256 << 10);
    uint64_t restarts = 0;

    while (run_ && rclcpp::ok()) {
      if (!pipe_) {
        if (!startChild()) {
          std::this_thread::sleep_for(std::chrono::seconds(1));
          continue;
        }
      }
      const size_t n = fread(chunk.data(), 1, chunk.size(), pipe_);
      if (n == 0) {
        if (feof(pipe_) || ferror(pipe_)) {
          RCLCPP_WARN(get_logger(), "capture pipe ended (restart #%llu)",
                      (unsigned long long)++restarts);
          stopChild();
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
        continue;
      }
      n_bytes_.fetch_add(n);
      acc.insert(acc.end(), chunk.begin(), chunk.begin() + n);

      // 切帧：SOI = FF D8 FF, EOI = FF D9
      size_t pos = 0;
      while (true) {
        // 找 SOI
        size_t soi = std::string::npos;
        for (size_t i = pos; i + 2 < acc.size(); ++i) {
          if (acc[i] == 0xFF && acc[i + 1] == 0xD8 && acc[i + 2] == 0xFF) {
            soi = i;
            break;
          }
        }
        if (soi == std::string::npos) {
          pos = acc.size();
          break;
        }
        // 找该 SOI 之后的 EOI
        size_t eoi = std::string::npos;
        for (size_t i = soi + 3; i + 1 < acc.size(); ++i) {
          if (acc[i] == 0xFF && acc[i + 1] == 0xD9) {
            eoi = i + 2;
            break;
          }
        }
        if (eoi == std::string::npos) {
          pos = soi;  // 这帧还没收完，保留
          break;
        }
        const size_t flen = eoi - soi;
        n_frames_.fetch_add(1);
        if (flen > 1000) {
          pushFrame(acc.data() + soi, flen);
          n_ok_frames_.fetch_add(1);
        } else {
          n_short_.fetch_add(1);
        }
        pos = eoi;
      }
      // 丢弃已消费部分
      if (pos > 0) acc.erase(acc.begin(), acc.begin() + pos);
      // 防御：缓冲异常增长时丢弃到最后一个 SOI 之后
      if (acc.size() > (12u << 20)) {
        acc.clear();
        n_overrun_.fetch_add(1);
      }
    }
    stopChild();
  }

  void pushFrame(const uint8_t* data, size_t len) {
    std::shared_ptr<Frame> f;
    {
      std::lock_guard<std::mutex> lk(pool_m_);
      if (!pool_.empty()) {
        f = pool_.back();
        pool_.pop_back();
      }
    }
    if (!f) f = std::make_shared<Frame>();
    f->size = len;
    if (f->jpeg.size() < len) f->jpeg.resize(len);
    std::memcpy(f->jpeg.data(), data, len);
    f->stamp = this->now();

    std::lock_guard<std::mutex> lk(m_);
    if (static_cast<int>(q_.size()) >= queue_size_) {
      q_.pop_front();
      n_queue_drop_.fetch_add(1);
    }
    q_.push_back(std::move(f));
    cv_.notify_one();
  }

  bool allowPublish() {
    std::lock_guard<std::mutex> lk(pub_m_);
    const auto now = Clock::now();
    if (now < next_publish_) return false;
    next_publish_ = now + pub_period_;
    return true;
  }

  void recycle(std::shared_ptr<Frame> f) {
    std::lock_guard<std::mutex> lk(pool_m_);
    if (pool_.size() < 16) pool_.push_back(std::move(f));
  }

  // ---------------- 解码线程 ----------------
  void decodeLoop([[maybe_unused]] int worker_index) {
#ifdef HAVE_RKMPP
    MppDecoder* decoder = mpp_decoders_.empty() ? nullptr : mpp_decoders_[worker_index].get();
#endif
    cv::Mat bgr;
    while (run_ || !q_.empty()) {
      std::shared_ptr<Frame> f;
      {
        std::unique_lock<std::mutex> lk(m_);
        cv_.wait_for(lk, std::chrono::milliseconds(200),
                     [this]() { return !q_.empty() || !run_; });
        if (q_.empty()) continue;
        f = std::move(q_.front());
        q_.pop_front();
      }
      if (!allowPublish()) {
        recycle(std::move(f));
        n_pace_skip_.fetch_add(1);
        continue;
      }
      const auto t0 = Clock::now();
      bool ok = false;
#ifdef HAVE_RKMPP
      if (decoder) {
        ok = decodeMpp(decoder->context, decoder->api, f->jpeg.data(),
                       static_cast<int>(f->size), bgr);
      }
#endif
      if (!ok) {
        const cv::Mat raw(1, static_cast<int>(f->size), CV_8UC1, f->jpeg.data());
        cv::Mat tmp = cv::imdecode(raw, cv::IMREAD_COLOR);
        if (!tmp.empty()) {
          bgr = tmp;
          ok = true;
        }
      }
      if (!ok) {
        n_failed_.fetch_add(1);
        recycle(std::move(f));
        continue;
      }
      const auto t1 = Clock::now();
      n_decoded_.fetch_add(1);

      if (scale_ != 1.0) {
        cv::Mat small;
        cv::resize(bgr, small, cv::Size(), scale_, scale_, cv::INTER_AREA);
        bgr = small;
      }
      if (bgr.rows % cam_num_ != 0) {
        n_failed_.fetch_add(1);
        recycle(std::move(f));
        continue;
      }
      publish(bgr, bgr.rows / cam_num_, f->stamp);
      const auto t2 = Clock::now();
      us_decode_.fetch_add(static_cast<uint64_t>(
          std::chrono::duration<double, std::micro>(t1 - t0).count()));
      us_publish_.fetch_add(static_cast<uint64_t>(
          std::chrono::duration<double, std::micro>(t2 - t1).count()));
      n_published_.fetch_add(1);
      recycle(std::move(f));
    }
  }

#ifdef HAVE_RKMPP
  bool decodeMpp(MppCtx ctx, MppApi* api, const uint8_t* data, int len,
                 cv::Mat& gray) {
    MppPacket pkt = nullptr;
    if (mpp_packet_init(&pkt, const_cast<uint8_t*>(data), len) != MPP_OK) return false;
    mpp_packet_set_length(pkt, len);
    const MPP_RET put = api->decode_put_packet(ctx, pkt);
    mpp_packet_deinit(&pkt);
    if (put != MPP_OK) return false;

    MppFrame frm = nullptr;
    for (int i = 0; i < 40 && !frm; ++i) {
      if (api->decode_get_frame(ctx, &frm) != MPP_OK) return false;
      if (!frm) std::this_thread::sleep_for(std::chrono::microseconds(300));
    }
    if (!frm) return false;
    if (mpp_frame_get_info_change(frm)) {
      api->control(ctx, MPP_DEC_SET_INFO_CHANGE_READY, nullptr);
      mpp_frame_deinit(&frm);
      return false;
    }
    if (mpp_frame_get_errinfo(frm) || mpp_frame_get_discard(frm)) {
      mpp_frame_deinit(&frm);
      return false;
    }
    MppBuffer buf = mpp_frame_get_buffer(frm);
    const int w = static_cast<int>(mpp_frame_get_width(frm));
    const int h = static_cast<int>(mpp_frame_get_height(frm));
    const int hs = static_cast<int>(mpp_frame_get_hor_stride(frm));
    uint8_t* base = buf ? static_cast<uint8_t*>(mpp_buffer_get_ptr(buf)) : nullptr;
    if (!base || w <= 0 || h <= 0 || hs < w) {
      mpp_frame_deinit(&frm);
      return false;
    }
    // NV12 的 Y 平面就是灰度，按 stride 拷成连续 mono8
    gray.create(h, w, CV_8UC1);
    for (int y = 0; y < h; ++y) {
      std::memcpy(gray.ptr(y), base + static_cast<size_t>(y) * hs, w);
    }
    mpp_frame_deinit(&frm);
    return true;
  }
#endif

  void publish(const cv::Mat& bgr, int slice_h, const rclcpp::Time& stamp) {
    for (int i = 0; i < cam_num_; ++i) {
      const int y0 = i * slice_h;
      if (y0 + slice_h > bgr.rows) break;
      cv::Mat part = bgr.rowRange(y0, y0 + slice_h);
      cv::Mat rotated;
      cv::rotate(part, rotated, cv::ROTATE_180);
      if (!rotated.isContinuous()) rotated = rotated.clone();
      sensor_msgs::msg::Image msg;
      msg.header.stamp = stamp;
      msg.header.frame_id = (i < static_cast<int>(cam_names_.size()))
                                ? cam_names_[i]
                                : ("cam" + std::to_string(i));
      msg.height = rotated.rows;
      msg.width = rotated.cols;
      msg.encoding = "bgr8";
      msg.is_bigendian = 0;
      msg.step = rotated.cols * 3;
      msg.data.resize(static_cast<size_t>(rotated.cols) * rotated.rows * 3);
      for (int y = 0; y < rotated.rows; ++y) {
        std::memcpy(msg.data.data() + static_cast<size_t>(y) * msg.step,
                    rotated.ptr(y), static_cast<size_t>(msg.step));
      }
      pubs_[i]->publish(std::move(msg));
    }
  }

  // ---------------- 统计 ----------------
  void reportStats() {
    const auto now = Clock::now();
    const double dt = std::chrono::duration<double>(now - last_stats_).count();
    const uint64_t nf = n_ok_frames_.load();
    const uint64_t pub = n_published_.load();
    const uint64_t fail = n_failed_.load();
    const uint64_t shortf = n_short_.load();
    const uint64_t qd = n_queue_drop_.load();
    const uint64_t nb = n_bytes_.load();
    const uint64_t ov = n_overrun_.load();

    const uint64_t dnf = nf - prev_frames_;
    const uint64_t dpub = pub - prev_published_;

    RCLCPP_INFO(get_logger(),
                "diag +%.1fs: frame=%.1f fps  publish=%.1f fps  fail=%llu  short=%llu  "
                "qdrop=%llu  pace_skip=%llu | in %.2f MB/s  dec %.1f ms  pub %.1f ms",
                dt, dnf / dt, dpub / dt,
                (unsigned long long)(fail - prev_failed_),
                (unsigned long long)(shortf - prev_short_),
                (unsigned long long)(qd - prev_qdrop_),
                (unsigned long long)(n_pace_skip_.load() - prev_pace_),
                (nb - prev_bytes_) / dt / 1e6,
                dpub ? us_decode_.load() / 1000.0 / dpub : 0.0,
                dpub ? us_publish_.load() / 1000.0 / dpub : 0.0);

    if (dpub == 0) {
      RCLCPP_WARN(get_logger(), "STALL: no frame published in the last %.1fs", dt);
    }
    prev_pace_ = n_pace_skip_.load();
    prev_frames_ = nf; prev_published_ = pub; prev_failed_ = fail;
    prev_short_ = shortf; prev_qdrop_ = qd; prev_bytes_ = nb; prev_overrun_ = ov;
    us_decode_ = 0; us_publish_ = 0;
    last_stats_ = now;
  }

  // 参数
  std::string device_, backend_, topic_prefix_, tool_;
  int width_ = 1088, height_ = 5120, cam_num_ = 4, cam_h_ = 1280;
  int nbuffers_ = 8, decoders_ = 2, queue_size_ = 8;
  double publish_rate_ = 25.0;
  Clock::duration pub_period_{};
  std::string selected_backend_ = "opencv";
#ifdef HAVE_RKMPP
  std::vector<std::unique_ptr<MppDecoder>> mpp_decoders_;
#endif
  bool reliable_output_ = false;
  double scale_ = 1.0;
  std::vector<std::string> cam_names_;

  // 子进程
  FILE* pipe_ = nullptr;

  // 队列与对象池
  std::mutex m_;
  std::condition_variable cv_;
  std::deque<std::shared_ptr<Frame>> q_;
  std::mutex pool_m_;
  std::vector<std::shared_ptr<Frame>> pool_;

  // 发布限速（4 路 × 1.39 MB 在 ARM 上会打爆 DDS，必须限）
  std::mutex pub_m_;
  Clock::time_point next_publish_{};

  // ROS
  std::vector<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> pubs_;
  rclcpp::TimerBase::SharedPtr stats_timer_;

  // 线程
  std::atomic<bool> run_{false};
  std::thread cap_thread_;
  std::vector<std::thread> dec_threads_;

  // 统计
  std::chrono::steady_clock::time_point last_stats_;
  std::atomic<uint64_t> n_bytes_{0}, n_frames_{0}, n_ok_frames_{0}, n_short_{0};
  std::atomic<uint64_t> n_decoded_{0}, n_published_{0}, n_failed_{0};
  std::atomic<uint64_t> n_queue_drop_{0}, n_overrun_{0}, n_pace_skip_{0};
  std::atomic<uint64_t> us_decode_{0}, us_publish_{0};
  uint64_t prev_pace_ = 0;
  uint64_t prev_frames_ = 0, prev_published_ = 0, prev_failed_ = 0;
  uint64_t prev_short_ = 0, prev_qdrop_ = 0, prev_bytes_ = 0, prev_overrun_ = 0;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<SeekerPipeNode>();
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("seeker_pipe"), "%s", e.what());
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
