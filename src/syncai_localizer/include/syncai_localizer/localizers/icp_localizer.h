#pragma once
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>

#include <filesystem>
#include <mutex>
#include <string>

#include "syncai_localizer/localizers/commons.h"

// Registration was switched from pcl::IterativeClosestPoint (point-to-point) to small_gicp's GICP.
// RegistrationPCL derives from pcl::Registration, and setInputTarget / setInputSource /
// setMaximumIterations / setMaxCorrespondenceDistance / align / hasConverged /
// getFinalTransformation / getFitnessScore are all there, so the flow of align() is unchanged.
// The reason for the switch is convergence quality, not speed (a rough + refine round takes
// 30-50 ms, well under the 200 ms period of today's update_hz of 5.0):
// a MID360 scan is sparse and unevenly distributed relative to the map, and point-to-point tends
// to slide along the wall in degenerate-geometry directions such as long corridors / large flat
// walls, whereas GICP's distribution-to-distribution uses the local covariance to pin that
// direction down; it is also far more tolerant of the mismatched voxel resolutions on the scan and
// map sides (0.25/0.1).
// The headers are entirely header-only (pcl_registration.hpp includes the impl itself at the end);
// linking small_gicp::small_gicp is only for the include path and the OpenMP flags.
#include <small_gicp/pcl/pcl_registration.hpp>

// One registration stage. The node runs two, rough then refine, under the same parameter
// names with a rough_ / refine_ prefix; auto_localize's search runs the same two.
struct StageConfig
{
  // Voxel size of the scan and of the map (m); <= 0 uses the cloud as it is.
  double scan_resolution = 0.1;
  double map_resolution = 0.1;
  // A converged stage whose fitness (pcl's mean squared NN distance, m^2) is above this fails.
  double score_thresh = 0.1;
  // small_gicp reports converged only when a step falls below the eps; hitting this limit is
  // not converged (PCL's ICP says converged either way). align() gates on that flag, so too
  // few iterations fails good fits every round. 20 is small_gicp's own default.
  int max_iteration = 20;
  // Converged when the Gauss-Newton step is below BOTH (rad, m). small_gicp's defaults; a
  // stage still dithering by a millimetre at max_iteration counts as failed however good its
  // fit, which is why the rough stage runs a looser pair in production (the params file has
  // the measurements).
  double rotation_eps = 2e-3;
  double translation_eps = 5e-4;
  // Without a bound RegistrationPCL pairs every point with something (1000 m): far wrong
  // pairs pull a guess that is off into a wrong pose.
  double max_corr_dist = 0.5;
  // "GICP" or "VGICP" (a voxelmap of the target, a larger basin). Both stages run GICP: VGICP
  // for rough bounced a parked robot between two solutions on robot01 (the params file).
  std::string registration_type = "GICP";
  // VGICP's voxel size (m); unused with GICP.
  double voxel_resolution = 0.5;
};

struct ICPConfig
{
  // Rough lands the scan inside refine's basin (its max_corr_dist) from a guess that may be
  // well off; refine's solution is the one that becomes the TF.
  StageConfig rough{0.25, 0.25, 0.2, 20, 2e-3, 5e-4, 2.0, "GICP", 1.0};
  StageConfig refine{0.1, 0.1, 0.1, 20, 2e-3, 5e-4, 0.5, "GICP", 0.5};

  // Thread count for GICP's covariance estimation and reduction. The localizer shares one CPU
  // with pointlio, so do not use every core.
  int num_threads = 4;
  // Number of neighbors used to estimate each point's local covariance (the same as pcl::GICP's
  // correspondence randomness). Values below 5 are clamped back to 5 by small_gicp.
  int num_neighbors = 20;
};

using StageRegistration = small_gicp::RegistrationPCL<PointType, PointType>;

// Everything a stage is told before its first target. The thread count has to be set before
// the first setInputTarget: RegistrationPCL builds its KD-tree then, with the count it has.
void configureStage(StageRegistration & icp, const StageConfig & stage, const ICPConfig & common);

// `cloud` voxelised at `resolution`, or copied when it is <= 0. Always a new cloud: the
// registration's setInputSource skips a pointer it has already seen (ICPLocalizer::setInput).
CloudType::Ptr voxelize(const CloudType::Ptr & cloud, double resolution);

// What one align() measured, beyond the pose. Filled on every call, including the ones that
// return false, so the caller can log why a round was lost. The Hessian is the refine stage's
// (the stage whose solution becomes the TF): small_gicp's final information matrix in the
// body-frame right-perturbation parameterisation [omega; v] -- localizers/localizability.h
// has the frame derivation and is what consumes it. Everything here was already computed by
// small_gicp and thrown away after the log line until 2026-10.
struct AlignInfo
{
  Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
  // Refine stage: inliers (source points that found a correspondence within
  // refine_max_corr_dist) over the voxelised source points it was given.
  size_t num_inliers = 0;
  size_t source_points = 0;
  double inlierRatio() const
  {
    return source_points == 0 ? 0.0 : static_cast<double>(num_inliers) / source_points;
  }
  // small_gicp's own Mahalanobis residual of the refine stage.
  double error = 0.0;
  // pcl::Registration::getFitnessScore() of each stage (mean squared NN distance, m^2).
  double fitness_rough = 0.0;
  double fitness_refine = 0.0;
  size_t iters_rough = 0;
  size_t iters_refine = 0;
  bool converged_rough = false;
  bool converged_refine = false;
  // Wall time of the whole round (both stages, including the covariance estimation of the
  // source clouds), the number update_hz has to fit. There was no measurement of this before
  // 2026-10: the "30-50 ms" in the docs dates from 2026-08.
  double elapsed_ms = 0.0;
};

class ICPLocalizer
{
public:
  explicit ICPLocalizer(const ICPConfig & config);

  // Reads and voxelises the PCD at `path` and makes it the target. False with `error` set when
  // the file is missing, unreadable or has no points; the previous map is kept then.
  bool loadMap(const std::string & path, std::string & error);

  void setInput(const CloudType::Ptr & cloud);

  // Rough then refine from `guess`; on success `guess` is overwritten with the refine solution.
  // `info` is filled either way.
  bool align(M4F & guess, AlignInfo & info);
  ICPConfig & config() { return m_config; }
  CloudType::Ptr roughMap()
  {
    std::lock_guard<std::mutex> lock(m_target_mutex);
    return m_rough_tgt;
  }
  CloudType::Ptr refineMap()
  {
    std::lock_guard<std::mutex> lock(m_target_mutex);
    return m_refine_tgt;
  }
  // The map only ever arrives through loadMap() (from the constructor's preload, relocalize or
  // the initialpose fallback); before it is loaded align() always fails, so sources such as
  // initialpose can check this first instead of silently swallowing the guess.
  bool isMapLoaded()
  {
    std::lock_guard<std::mutex> lock(m_target_mutex);
    return !m_refine_tgt->empty() && !m_rough_tgt->empty();
  }

private:
  ICPConfig m_config;
  // guards m_rough_tgt / m_refine_tgt: loadMap() may run on the service
  // thread while align() runs on the timer thread
  std::mutex m_target_mutex;
  StageRegistration m_refine_icp;
  StageRegistration m_rough_icp;
  CloudType::Ptr m_refine_inp;
  CloudType::Ptr m_rough_inp;
  CloudType::Ptr m_refine_tgt;
  CloudType::Ptr m_rough_tgt;
  std::string m_pcd_path;
};
