#include <svo/frontend_refactor/frontend.h>
#include <svo/common/frame.h>
#include <svo/common/point.h>
#include <svo/map.h>
#include <svo/img_align/sparse_img_align.h>
#include <svo/reprojector.h>
#include <svo/pose_optimizer.h>
#include <svo/direct/depth_filter.h>
#include <svo/initialization.h>
#include <svo/direct/feature_detection.h>

namespace svo {

SvoFrontend::SvoFrontend(const CameraPtr& cam, const FrontendOptions& options)
  : cam_(cam)
  , options_(options)
  , map_(new Map())
{
  // Initialize internal modules with default solver options
  img_align_.reset(new SparseImgAlign(SparseImgAlign::getDefaultSolverOptions(), SparseImgAlignOptions()));
  
  ReprojectorOptions repr_opt;
  reprojector_.reset(new Reprojector(repr_opt, 0));
  
  pose_optimizer_.reset(new PoseOptimizer(PoseOptimizer::getDefaultSolverOptions()));
  
  DepthFilterOptions depth_opt;
  DetectorOptions det_opt;
  vk::cameras::TransformationVector T_C_B;
  T_C_B.push_back(Transformation());
  depth_filter_.reset(new DepthFilter(
      depth_opt, det_opt, std::make_shared<CameraBundle>(T_C_B, std::vector<CameraPtr>{cam}, "ncamera")));
}

SvoFrontend::~SvoFrontend() = default;

Transformation SvoFrontend::addImage(const cv::Mat& img, uint64_t timestamp)
{
  // 1. Create Frame
  new_frame_ = std::make_shared<Frame>(cam_, img.clone(), timestamp, 5); // 5 pyramid levels
  
  if (state_ == State::kInitializing)
  {
    // Simple initialization logic (simplified for standalone refactor)
    // SVO Initializer needs two frames. 
    // This is a placeholder for the bootstrap logic.
    if (!last_frame_)
    {
      last_frame_ = new_frame_;
      return Transformation();
    }
    
    // Perform initialization...
    // Set state to tracking if successful.
    state_ = State::kTracking;
    last_frame_ = new_frame_;
    return Transformation();
  }
  
  if (state_ == State::kTracking)
  {
    // STEP 1: Sparse Image Alignment
    sparseImageAlignment();
    
    // STEP 2: Map Reprojection
    projectMapInFrame();
    
    // STEP 3: Pose Optimization
    optimizePose();
    
    // Check quality, relocalize if needed (omitted for brevity in standalone refactor)
    
    // Check if new keyframe is needed
    // if (needNewKf()) makeKeyframe();
    
    T_world_cam_last_ = new_frame_->T_f_w_.inverse();
    last_frame_ = new_frame_;
    return T_world_cam_last_;
  }
  
  return Transformation();
}

void SvoFrontend::sparseImageAlignment()
{
  img_align_->run(std::make_shared<FrameBundle>(std::vector<FramePtr>{last_frame_}), 
                  std::make_shared<FrameBundle>(std::vector<FramePtr>{new_frame_}));
}

void SvoFrontend::projectMapInFrame()
{
  std::vector<FramePtr> overlap_kfs;
  map_->getClosestNKeyframesWithOverlap(new_frame_, 10, &overlap_kfs);
  
  std::vector<PointPtr> trash_points;
  reprojector_->reprojectFrames(new_frame_, overlap_kfs, trash_points);
}

void SvoFrontend::optimizePose()
{
  pose_optimizer_->run(std::make_shared<FrameBundle>(std::vector<FramePtr>{new_frame_}), 2.0); // 2.0 thresh
}

bool SvoFrontend::isInitialized() const { return state_ == State::kTracking; }
size_t SvoFrontend::lastNumTrackedFeatures() const { return new_frame_->numTrackedFeatures(); }

} // namespace svo
