#include "icp_localizer.h"
#include <cmath>

namespace {
// Match the global verifier's inlier radius. PCL fitness compares squared distances.
constexpr double kCorrespondenceDistance = 0.75;
constexpr double kFitnessSquaredRange = kCorrespondenceDistance * kCorrespondenceDistance;
}

ICPLocalizer::ICPLocalizer(const ICPConfig &config) : m_config(config)
{
    m_refine_inp.reset(new CloudType);
    m_refine_tgt.reset(new CloudType);
    m_rough_inp.reset(new CloudType);
    m_rough_tgt.reset(new CloudType);
}
bool ICPLocalizer::loadMap(const std::string &path)
{
    if (!std::filesystem::exists(path))
    {
        std::cerr << "Map file not found: " << path << std::endl;
        return false;
    }
    pcl::PCDReader reader;
    CloudType::Ptr cloud(new CloudType);
    reader.read(path, *cloud);
    if (m_config.refine_map_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.refine_map_resolution, m_config.refine_map_resolution, m_config.refine_map_resolution);
        m_voxel_filter.setInputCloud(cloud);
        m_voxel_filter.filter(*m_refine_tgt);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *m_refine_tgt);
    }

    if (m_config.rough_map_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.rough_map_resolution, m_config.rough_map_resolution, m_config.rough_map_resolution);
        m_voxel_filter.setInputCloud(cloud);
        m_voxel_filter.filter(*m_rough_tgt);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *m_rough_tgt);
    }
    return true;
}
void ICPLocalizer::setInput(const CloudType::Ptr &cloud)
{
    if (m_config.refine_scan_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.refine_scan_resolution, m_config.refine_scan_resolution, m_config.refine_scan_resolution);
        m_voxel_filter.setInputCloud(cloud);
        m_voxel_filter.filter(*m_refine_inp);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *m_refine_inp);
    }

    if (m_config.rough_scan_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.rough_scan_resolution, m_config.rough_scan_resolution, m_config.rough_scan_resolution);
        m_voxel_filter.setInputCloud(cloud);
        m_voxel_filter.filter(*m_rough_inp);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *m_rough_inp);
    }
}

bool ICPLocalizer::align(M4F &guess)
{
    m_diagnostics = ICPDiagnostics{};
    CloudType::Ptr aligned_cloud(new CloudType);
    if (m_refine_tgt->size() == 0 || m_rough_tgt->size() == 0) {
        m_diagnostics.reason = "empty_map";
        return false;
    }
    m_rough_icp.setMaxCorrespondenceDistance(kCorrespondenceDistance);
    m_rough_icp.setMaximumIterations(m_config.rough_max_iteration);
    m_rough_icp.setInputSource(m_rough_inp);
    m_rough_icp.setInputTarget(m_rough_tgt);
    m_rough_icp.align(*aligned_cloud, guess);
    m_diagnostics.rough_converged = m_rough_icp.hasConverged();
    if (!m_diagnostics.rough_converged || !m_rough_icp.getFinalTransformation().allFinite()) {
        m_diagnostics.reason = "rough_not_converged";
        return false;
    }
    m_diagnostics.rough_score = m_rough_icp.getFitnessScore(kFitnessSquaredRange);
    if (!std::isfinite(m_diagnostics.rough_score) || m_diagnostics.rough_score > m_config.rough_score_thresh) {
        m_diagnostics.reason = "rough_score_rejected";
        return false;
    }
    m_refine_icp.setMaxCorrespondenceDistance(kCorrespondenceDistance);
    m_refine_icp.setMaximumIterations(m_config.refine_max_iteration);
    m_refine_icp.setInputSource(m_refine_inp);
    m_refine_icp.setInputTarget(m_refine_tgt);
    m_refine_icp.align(*aligned_cloud, m_rough_icp.getFinalTransformation());
    m_diagnostics.refine_converged = m_refine_icp.hasConverged();
    if (!m_diagnostics.refine_converged || !m_refine_icp.getFinalTransformation().allFinite()) {
        m_diagnostics.reason = "refine_not_converged";
        return false;
    }
    m_diagnostics.refine_score = m_refine_icp.getFitnessScore(kFitnessSquaredRange);
    if (!std::isfinite(m_diagnostics.refine_score) || m_diagnostics.refine_score > m_config.refine_score_thresh) {
        m_diagnostics.reason = "refine_score_rejected";
        return false;
    }
    m_diagnostics.reason = "accepted";
    guess = m_refine_icp.getFinalTransformation();
    return true;
}