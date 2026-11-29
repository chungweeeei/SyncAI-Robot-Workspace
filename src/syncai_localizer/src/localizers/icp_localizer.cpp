#include "syncai_localizer/localizers/icp_localizer.h"

#include <rclcpp/logging.hpp>

#include <chrono>
#include <cmath>

namespace
{
// For logging: prints a 4x4 pose's translation (m) and ZYX Euler angles (deg), so the jumps of the
// ICP solution can be compared round by round.
void logPose(const char * tag, const M4F & T)
{
  const float rad2deg = 180.f / static_cast<float>(M_PI);
  const float roll = std::atan2(T(2, 1), T(2, 2)) * rad2deg;
  const float pitch = std::asin(-T(2, 0)) * rad2deg;
  const float yaw = std::atan2(T(1, 0), T(0, 0)) * rad2deg;
  RCLCPP_INFO(
    rclcpp::get_logger("icp_localizer"), "%s: t=(%.3f, %.3f, %.3f)m rpy=(%.2f, %.2f, %.2f)deg", tag,
    T(0, 3), T(1, 3), T(2, 3), roll, pitch, yaw);
}

// For logging: prints the convergence status of one registration stage. fitness is
// pcl::Registration's getFitnessScore() (the mean squared nearest-neighbor distance from the
// registered source to the target, in m²), which does not depend on the algorithm, so the physical
// meaning of *_score_thresh is unchanged after the switch to GICP; error / num_inliers are
// small_gicp's own Mahalanobis residual and inlier count, used to tell, when the threshold blocks
// an update, whether the scan does not match or there simply are not enough inliers. The refine
// line also carries the round's wall time (both stages), so a replay shows what update_hz has
// to fit -- and what the accumulated source window (track_accum_scans) costs.
void logResult(
  const char * tag, const small_gicp::RegistrationResult & r, double fitness,
  double elapsed_ms = -1.0)
{
  if (elapsed_ms < 0.0) {
    RCLCPP_INFO(
      rclcpp::get_logger("icp_localizer"),
      "%s: converged=%s iters=%zu inliers=%zu error=%.4f fitness=%.4f", tag,
      r.converged ? "yes" : "no", r.iterations, r.num_inliers, r.error, fitness);
  } else {
    RCLCPP_INFO(
      rclcpp::get_logger("icp_localizer"),
      "%s: converged=%s iters=%zu inliers=%zu error=%.4f fitness=%.4f ms=%.1f", tag,
      r.converged ? "yes" : "no", r.iterations, r.num_inliers, r.error, fitness, elapsed_ms);
  }
}

double msSince(const std::chrono::steady_clock::time_point & t0)
{
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}
}  // namespace

void configureStage(StageRegistration & icp, const StageConfig & stage, const ICPConfig & common)
{
  icp.setNumThreads(common.num_threads);
  icp.setCorrespondenceRandomness(common.num_neighbors);
  icp.setRegistrationType(stage.registration_type);
  icp.setVoxelResolution(stage.voxel_resolution);
  icp.setMaxCorrespondenceDistance(stage.max_corr_dist);
  // setRotationEpsilon is small_gicp's own; setTransformationEpsilon is pcl::Registration's,
  // which RegistrationPCL reads as the translation step in metres (not the squared value PCL's
  // own ICP documents). Both feed the converged() that align() gates on.
  icp.setRotationEpsilon(stage.rotation_eps);
  icp.setTransformationEpsilon(stage.translation_eps);
  icp.setMaximumIterations(stage.max_iteration);
}

CloudType::Ptr voxelize(const CloudType::Ptr & cloud, double resolution)
{
  CloudType::Ptr out(new CloudType);
  if (resolution <= 0) {
    pcl::copyPointCloud(*cloud, *out);
    return out;
  }
  // A filter of its own per call: loadMap runs on the services' thread while setInput runs on
  // the timer's.
  pcl::VoxelGrid<PointType> filter;
  filter.setLeafSize(resolution, resolution, resolution);
  filter.setInputCloud(cloud);
  filter.filter(*out);
  return out;
}

ICPLocalizer::ICPLocalizer(const ICPConfig & config) : m_config(config)
{
  m_refine_inp.reset(new CloudType);
  m_refine_tgt.reset(new CloudType);
  m_rough_inp.reset(new CloudType);
  m_rough_tgt.reset(new CloudType);
  configureStage(m_rough_icp, m_config.rough, m_config);
  configureStage(m_refine_icp, m_config.refine, m_config);
}

bool ICPLocalizer::loadMap(const std::string & path, std::string & error)
{
  if (!std::filesystem::exists(path)) {
    error = "file not found";
    return false;
  }
  pcl::PCDReader reader;
  CloudType::Ptr cloud(new CloudType);
  if (const int status = reader.read(path, *cloud); status < 0) {
    error = "not a readable PCD (pcl::PCDReader returned " + std::to_string(status) + ")";
    return false;
  }

  // The slow part (file IO + downsampling) works on local clouds, so align()
  // keeps running on the previous map meanwhile; only the pointer swap at the
  // end takes the lock.
  CloudType::Ptr refine_tgt = voxelize(cloud, m_config.refine.map_resolution);
  CloudType::Ptr rough_tgt = voxelize(cloud, m_config.rough.map_resolution);

  if (refine_tgt->empty() || rough_tgt->empty()) {
    error = "no points (" + std::to_string(cloud->size()) + " in the file)";
    return false;
  }

  std::lock_guard<std::mutex> lock(m_target_mutex);
  m_refine_tgt.swap(refine_tgt);
  m_rough_tgt.swap(rough_tgt);
  // The target is set only here, once. The whole map gets built into two trees: RegistrationPCL
  // builds its own small_gicp KdTree at setInputTarget time (multi-threaded, used for
  // registration), and pcl::Registration builds its FLANN tree on the first align afterwards
  // (initCompute checks target_cloud_updated_; only getFitnessScore uses it). Both are built only
  // once; calling setInputTarget on every align would rebuild the whole map's trees twice per
  // cycle. The target's GICP covariances are likewise estimated once over the whole map on the
  // first align and then cached.
  m_rough_icp.setInputTarget(m_rough_tgt);
  m_refine_icp.setInputTarget(m_refine_tgt);
  return true;
}

void ICPLocalizer::setInput(const CloudType::Ptr & cloud)
{
  // Allocate a fresh cloud every round; the new scan must not be filtered into the same reused
  // Ptr: the first line of RegistrationPCL::setInputSource() is `if (input_ == cloud) return;`,
  // so an identical pointer skips everything — the source KdTree is not rebuilt and the previous
  // round's source covariances are not cleared (computeTransformation only re-estimates them when
  // the size differs), so GICP would register the new scan with the old scan's covariances.
  // pcl::IterativeClosestPoint has no such early return, which is why the original
  // buffer-reusing code was safe under it.
  m_refine_inp = voxelize(cloud, m_config.refine.scan_resolution);
  m_rough_inp = voxelize(cloud, m_config.rough.scan_resolution);
}

bool ICPLocalizer::align(M4F & guess, AlignInfo & info)
{
  const auto t0 = std::chrono::steady_clock::now();
  info = AlignInfo();
  info.source_points = m_refine_inp->size();

  // held for the whole alignment so loadMap() cannot swap the targets
  // mid-ICP; worst case a pending swap waits one align (~tens of ms)
  std::lock_guard<std::mutex> lock(m_target_mutex);
  CloudType::Ptr aligned_cloud(new CloudType);

  // coarse-to-fine strategy; the target was already set in loadMap(), only the source is swapped
  // here, so an align never triggers a rebuild of the target KD-tree.
  if (m_refine_tgt->size() == 0 || m_rough_tgt->size() == 0) return false;

  logPose("guess ", guess);

  m_rough_icp.setInputSource(m_rough_inp);
  m_rough_icp.align(*aligned_cloud, guess);
  double rough_score = m_rough_icp.getFitnessScore();
  // Both stages log before the threshold check: after the switch to GICP, hasConverged() went from
  // "almost always true" to something that really does block (see the note on
  // StageConfig::max_iteration), so when localization is stuck it must be obvious at a glance
  // whether converged failed or the score did.
  const small_gicp::RegistrationResult & rough = m_rough_icp.getRegistrationResult();
  logResult("rough ", rough, rough_score);
  info.fitness_rough = rough_score;
  info.iters_rough = rough.iterations;
  info.converged_rough = rough.converged;
  if (!m_rough_icp.hasConverged() || rough_score > m_config.rough.score_thresh) {
    info.elapsed_ms = msSince(t0);
    return false;
  }
  m_refine_icp.setInputSource(m_refine_inp);
  m_refine_icp.align(*aligned_cloud, m_rough_icp.getFinalTransformation());
  double refine_score = m_refine_icp.getFitnessScore();
  const small_gicp::RegistrationResult & refine = m_refine_icp.getRegistrationResult();
  info.elapsed_ms = msSince(t0);
  logResult("refine", refine, refine_score, info.elapsed_ms);
  info.fitness_refine = refine_score;
  info.iters_refine = refine.iterations;
  info.converged_refine = refine.converged;
  info.num_inliers = refine.num_inliers;
  info.error = refine.error;
  info.H = refine.H;
  if (!m_refine_icp.hasConverged() || refine_score > m_config.refine.score_thresh) return false;
  guess = m_refine_icp.getFinalTransformation();

  return true;
}
