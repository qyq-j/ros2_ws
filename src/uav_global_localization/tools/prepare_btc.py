"""Adapt upstream in the build tree only: remove ROS1 visualization helpers."""
import pathlib
import re
import sys
src, dst = map(pathlib.Path, sys.argv[1:])
(dst / 'include').mkdir(parents=True, exist_ok=True)
header = (src / 'include/btc.h').read_text()
code = (src / 'src/btc.cpp').read_text()
# Ubuntu 22.04 ships Ceres 2.0; Manifold was introduced in 2.1.
code = code.replace('ceres::Manifold *quaternion_manifold = new ceres::EigenQuaternionManifold;', '''
#if CERES_VERSION_MAJOR > 2 || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 1)
  ceres::Manifold *quaternion_manifold = new ceres::EigenQuaternionManifold;
#else
  ceres::LocalParameterization *quaternion_manifold = new ceres::EigenQuaternionParameterization;
#endif
''')
# The four helpers have no callers in the descriptor algorithm.
names = re.findall(r'void\s+(\w+)\s*\([^;]*ros::Publisher[^;]*;', header)
names.append('CalcQuation')
for name in names:
    header = re.sub(r'void\s+' + name + r'\s*\([^;]*;', '', header)
    match = re.search(r'void\s+' + name + r'\s*\(', code)
    if match:
        start = code.index('{', match.start())
        depth, end = 1, start + 1
        while depth:
            depth += (code[end] == '{') - (code[end] == '}')
            end += 1
        code = code[:match.start()] + code[end:]
header = '\n'.join(line for line in header.splitlines() if not any(s in line for s in ['#include <ros/', '#include <visualization_msgs/', '#include <cv_bridge/']))
header = '#include <iostream>\n#include <pcl/common/transforms.h>\n' + header
code = code.replace('ROS_ERROR_STREAM("No STDescs!");', 'std::cerr << "No BTC descriptors" << std::endl;')
# Upstream decrements end() for empty plane lists on sparse query scans.
code = code.replace('for (auto iter = origin_list.end() - 1;', 'if (origin_list.empty()) return;\n  for (auto iter = origin_list.end() - 1;')
# Empty feature sets are valid on sparse scans. Avoid constructing empty KDTrees.
signature = 'void BtcDescManager::non_maxi_suppression(\n    std::vector<BinaryDescriptor> &binary_list) {'
code = code.replace(signature, signature+'\n  if (binary_list.empty()) return;')
signature = 'void BtcDescManager::generate_btc(\n    const std::vector<BinaryDescriptor> &binary_list, const int &frame_id,\n    std::vector<BTC> &btc_list) {'
code = code.replace(signature, signature+'\n  if (binary_list.size()<3) { btc_list.clear(); return; }')
# Expose several hypotheses using the upstream selector and verifier unchanged.
# This extension exists only in the generated build tree.
header = header.replace('class BtcDescManager {', '''struct BtcHypothesis {
  int id; double score;
  double local_score = -1.0;
  double global_score = -1.0;
  Eigen::Vector3d translation; Eigen::Matrix3d rotation;
  std::vector<std::pair<BTC,BTC>> pairs;
};
struct BtcSearchStats {
  int rough_candidates = 0;
  int triangle_consistent = 0;
  int local_pass = 0;
  int global_pass = 0;
  double best_local = -1.0;
  double best_global = -1.0;
};
class BtcDescManager {''')
header = header.replace('  // add descriptors to database', '''  std::vector<BtcHypothesis> SearchCandidates(
      const std::vector<BTC>& descriptors, size_t limit,
      BtcSearchStats* stats = nullptr,
      const pcl::PointCloud<pcl::PointXYZINormal>::Ptr& global_planes = nullptr,
      double plane_threshold = -1.0, int clusters_per_candidate = 3);
  void SelectCandidates(const std::vector<BTC>& query, std::vector<BTCMatchList>& out) { candidate_selector(query, out); }
  std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> TriangleClusters(
      const BTCMatchList& candidate, int max_clusters, int min_votes);
  double ScorePlanes(const pcl::PointCloud<pcl::PointXYZINormal>::Ptr& source,
                     const pcl::PointCloud<pcl::PointXYZINormal>::Ptr& target,
                     const std::pair<Eigen::Vector3d, Eigen::Matrix3d>& transform) {
    return plane_geometric_verify(source, target, transform);
  }
  // add descriptors to database''')
extension = '''
std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> BtcDescManager::TriangleClusters(
    const BTCMatchList& candidate, int max_clusters, int min_votes) {
  std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> clusters;
  const auto& list = candidate.match_list_;
  if (static_cast<int>(list.size()) < min_votes) return clusters;
  std::vector<char> used(list.size(), 0);
  const double dis_threshold = 3.0;
  const int skip_len = static_cast<int>(list.size() / 50) + 1;
  const int use_size = static_cast<int>(list.size()) / skip_len;
  for (int c = 0; c < max_clusters; ++c) {
    int best_votes = 0, best_index = -1;
    Eigen::Vector3d best_t;
    Eigen::Matrix3d best_rot;
    for (int i = 0; i < use_size; ++i) {
      const int index = i * skip_len;
      if (used[index]) continue;
      auto pair = list[index];
      Eigen::Vector3d t;
      Eigen::Matrix3d rot;
      triangle_solver(pair, t, rot);
      int votes = 0;
      for (size_t j = 0; j < list.size(); ++j) {
        if (used[j]) continue;
        const auto& v = list[j];
        const double da = (rot * v.first.binary_A_.location_ + t - v.second.binary_A_.location_).norm();
        const double db = (rot * v.first.binary_B_.location_ + t - v.second.binary_B_.location_).norm();
        const double dc = (rot * v.first.binary_C_.location_ + t - v.second.binary_C_.location_).norm();
        if (da < dis_threshold && db < dis_threshold && dc < dis_threshold) ++votes;
      }
      if (votes > best_votes) {
        best_votes = votes; best_index = index; best_t = t; best_rot = rot;
      }
    }
    if (best_votes < min_votes || best_index < 0) break;
    for (size_t j = 0; j < list.size(); ++j) {
      if (used[j]) continue;
      const auto& v = list[j];
      const double da = (best_rot * v.first.binary_A_.location_ + best_t - v.second.binary_A_.location_).norm();
      const double db = (best_rot * v.first.binary_B_.location_ + best_t - v.second.binary_B_.location_).norm();
      const double dc = (best_rot * v.first.binary_C_.location_ + best_t - v.second.binary_C_.location_).norm();
      if (da < dis_threshold && db < dis_threshold && dc < dis_threshold) used[j] = 1;
    }
    clusters.push_back({best_t, best_rot});
  }
  return clusters;
}

std::vector<BtcHypothesis> BtcDescManager::SearchCandidates(
    const std::vector<BTC>& descriptors, size_t limit, BtcSearchStats* stats,
    const pcl::PointCloud<pcl::PointXYZINormal>::Ptr& global_planes,
    double plane_threshold, int clusters_per_candidate) {
  std::vector<BtcHypothesis> output;
  if (stats) *stats = BtcSearchStats();
  if (descriptors.empty()) return output;
  if (plane_threshold < 0) plane_threshold = config_setting_.icp_threshold_;
  std::vector<BTCMatchList> candidates;
  candidate_selector(descriptors, candidates);
  if (stats) stats->rough_candidates = static_cast<int>(candidates.size());
  if (candidates.empty() || plane_cloud_vec_.empty()) return output;
  if (getenv("BTC_DEBUG_CAND")) {
    for (auto& c : candidates)
      std::cout << "ROUGH id=" << c.match_id_.second << " matches=" << c.match_list_.size() << std::endl;
  }
  const auto& query_planes = plane_cloud_vec_.back();
  for (auto& c : candidates) {
    const int id = c.match_id_.second;
    if (id < 0 || id >= static_cast<int>(plane_cloud_vec_.size())) continue;
    auto clusters = TriangleClusters(c, clusters_per_candidate, 4);
    if (!clusters.empty() && stats) ++stats->triangle_consistent;
    for (auto& pose : clusters) {
      const double local = query_planes->empty()
                               ? -1.0
                               : plane_geometric_verify(query_planes, plane_cloud_vec_[id], pose);
      const double global = (global_planes && !global_planes->empty() && !query_planes->empty())
                                ? plane_geometric_verify(query_planes, global_planes, pose)
                                : -1.0;
      if (stats) {
        stats->best_local = std::max(stats->best_local, local);
        stats->best_global = std::max(stats->best_global, global);
      }
      if (local > plane_threshold && stats) ++stats->local_pass;
      if (global > plane_threshold && stats) ++stats->global_pass;
      if (getenv("BTC_DEBUG_POSE"))
        std::cout << "CAND id=" << id << " local=" << local << " global=" << global
                  << " t=" << pose.first.transpose() << std::endl;
      BtcHypothesis hypothesis;
      hypothesis.id = id;
      hypothesis.local_score = local;
      hypothesis.global_score = global;
      hypothesis.score = std::max(local, global);
      hypothesis.translation = pose.first;
      hypothesis.rotation = pose.second;
      output.push_back(std::move(hypothesis));
    }
  }
  std::stable_sort(output.begin(), output.end(), [](const BtcHypothesis& a, const BtcHypothesis& b) {
    return a.score > b.score;
  });
  if (output.size() > limit) output.resize(limit);
  return output;
}
'''
for target,content in [(dst/'include/btc.h',header),(dst/'btc.cpp',code),
                       (dst/'btc_candidates.cpp','#include "include/btc.h"\n#include <algorithm>\n'+extension)]:
    if not target.exists() or target.read_text()!=content:
        target.write_text(content)
