#pragma once

#include <svo/common/types.h>
#include <svo/common/camera_fwd.h>
#include <svo/common/frame.h>
#include <svo/global.h>
#include <svo/reprojector.h>
#include <svo/pose_optimizer.h>
#include <svo/img_align/sparse_img_align.h>

namespace svo {

class Map;
using MapPtr = std::shared_ptr<Map>;

/// Options for the Frontend Pipeline.
struct PipelineOptions
{
  size_t img_align_max_num_features = 0;
  double img_align_prior_lambda_rot = 0.0;
  double img_align_prior_lambda_trans = 0.0;
  double poseoptim_thresh = 2.0;
  double poseoptim_prior_lambda = 0.0;
  bool trace_statistics = false;
  size_t quality_min_fts = 50;
  bool use_async_reprojectors = false;
  int structure_optimization_max_pts = 20;
  double backend_scale_stable_thresh = 0.02;
};

/**
 * @brief Standalone module for the SVO Frontend Pipeline.
 * 
 * Encapsulates Sparse Image Alignment, Reprojection, and Pose Optimization.
 */
class Pipeline
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  
  Pipeline(const PipelineOptions& options,
           const SparseImgAlignBasePtr& sparse_img_align,
           const std::vector<ReprojectorPtr>& reprojectors,
           const PoseOptimizerPtr& pose_optimizer);

  ~Pipeline() = default;

  /// STEP 1: Sparse Image Alignment
  size_t sparseImageAlignment(
      const FrameBundlePtr& last_frames,
      const FrameBundlePtr& new_frames,
      bool have_motion_prior,
      const Transformation& T_newimu_lastimu_prior,
      const MapPtr& map);

  /// STEP 2: Map Reprojection & Feature Alignment
  size_t projectMapInFrame(
      const MapPtr& map,
      const FrameBundlePtr& new_frames,
      const CameraBundle::Ptr& cams,
      std::vector<std::vector<FramePtr>>& overlap_kfs,
      bool is_in_recovery,
      const GlobalMapPtr& global_map);

  /// STEP 3: Pose Optimization
  size_t optimizePose(
      const FrameBundlePtr& new_frames,
      bool have_motion_prior);

  /// STEP 4: Structure Optimization
  void optimizeStructure(
      const FrameBundlePtr& frames,
      int max_n_pts,
      int max_iter);

private:
  PipelineOptions options_;
  SparseImgAlignBasePtr sparse_img_align_;
  std::vector<ReprojectorPtr> reprojectors_;
  PoseOptimizerPtr pose_optimizer_;
};

} // namespace svo
