#pragma once

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

// Runs in the PGO node's single-threaded executor. Store one scan at a time
// on disk and keep only its timestamp and size in memory.
class DenseRgbMap
{
public:
    struct Correction
    {
        double stamp;
        Eigen::Quaterniond rotation;
        Eigen::Vector3d translation;
    };

    explicit DenseRgbMap(std::uint64_t max_bytes) : max_bytes_(max_bytes)
    {
        file_.reset(std::tmpfile());
        if (!file_)
            throw std::system_error(errno, std::generic_category(), "create RGB scan spool");
    }

    bool append(double stamp, const pcl::PointCloud<pcl::PointXYZRGB> &cloud)
    {
        if (!frames_.empty() && stamp <= frames_.back().stamp)
        {
            ++dropped_;
            return false;
        }
        if (write_failed_ || (max_bytes_ - bytes()) / sizeof(Point) < cloud.size())
        {
            ++dropped_;
            return false;
        }
        points_.clear();
        points_.reserve(cloud.size());
        for (const auto &p : cloud)
        {
            if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
                points_.push_back({p.x, p.y, p.z, p.rgba & 0x00ffffffu});
        }
        if (points_.empty())
            return true;
        if (std::fwrite(points_.data(), sizeof(Point), points_.size(), file_.get()) != points_.size() ||
            std::fflush(file_.get()) != 0)
        {
            write_failed_ = true;
            ++dropped_;
            return false;
        }
        frames_.push_back({stamp, points_.size()});
        count_ += points_.size();
        return true;
    }

    std::size_t frames() const { return frames_.size(); }
    std::uint64_t points() const { return count_; }
    std::size_t dropped() const { return dropped_; }

    void save(const std::filesystem::path &file, const std::vector<Correction> &anchors)
    {
        if (frames_.empty() || anchors.empty())
            throw std::runtime_error("no RGB frames or optimized poses");
        if (write_failed_)
            throw std::runtime_error("RGB scan spool write failed");
        if (std::filesystem::space(file.parent_path()).available < bytes() + 4096)
            throw std::runtime_error("not enough disk space for map_rgb.pcd");
        if (std::fseek(file_.get(), 0, SEEK_SET) != 0)
            throw std::system_error(errno, std::generic_category(), "rewind RGB scan spool");

        auto partial = file;
        partial += ".tmp";
        try
        {
            std::ofstream output;
            output.exceptions(std::ios::failbit | std::ios::badbit);
            output.open(partial, std::ios::binary | std::ios::trunc);
            output << "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z rgb\n"
                      "SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH "
                   << count_ << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS "
                   << count_ << "\nDATA binary\n";
            for (const auto &frame : frames_)
            {
                points_.resize(frame.size);
                if (std::fread(points_.data(), sizeof(Point), points_.size(), file_.get()) != points_.size())
                    throw std::runtime_error("incomplete RGB scan spool");
                const Correction correction = interpolate(frame.stamp, anchors);
                const Eigen::Matrix3d rotation = correction.rotation.toRotationMatrix();
                for (auto &point : points_)
                {
                    const Eigen::Vector3d xyz =
                        rotation * Eigen::Vector3d(point.x, point.y, point.z) + correction.translation;
                    point.x = static_cast<float>(xyz.x());
                    point.y = static_cast<float>(xyz.y());
                    point.z = static_cast<float>(xyz.z());
                }
                output.write(reinterpret_cast<const char *>(points_.data()), points_.size() * sizeof(Point));
            }
            output.close();
            seek_end();
            std::filesystem::rename(partial, file);
        }
        catch (...)
        {
            std::error_code ignored;
            std::filesystem::remove(partial, ignored);
            if (std::fseek(file_.get(), 0, SEEK_END) != 0)
                write_failed_ = true;
            throw;
        }
    }

    static Correction interpolate(double stamp, const std::vector<Correction> &anchors)
    {
        const auto next = std::lower_bound(anchors.begin(), anchors.end(), stamp,
            [](const Correction &anchor, double query) { return anchor.stamp < query; });
        if (next == anchors.begin())
            return anchors.front();
        if (next == anchors.end())
            return anchors.back();
        const auto &a = *(next - 1);
        const auto &b = *next;
        const double fraction = (stamp - a.stamp) / (b.stamp - a.stamp);
        return {stamp, a.rotation.slerp(fraction, b.rotation).normalized(),
                (1.0 - fraction) * a.translation + fraction * b.translation};
    }

private:
    struct Point { float x, y, z; std::uint32_t rgb; };
    static_assert(sizeof(Point) == 16);
    struct Frame { double stamp; std::size_t size; };

    void seek_end()
    {
        if (std::fseek(file_.get(), 0, SEEK_END) != 0)
            throw std::system_error(errno, std::generic_category(), "seek RGB scan spool");
    }
    std::uint64_t bytes() const { return count_ * sizeof(Point); }

    std::unique_ptr<std::FILE, decltype(&std::fclose)> file_{nullptr, &std::fclose};
    std::vector<Frame> frames_;
    std::vector<Point> points_;
    std::uint64_t max_bytes_;
    std::uint64_t count_{0};
    std::size_t dropped_{0};
    bool write_failed_{false};
};
