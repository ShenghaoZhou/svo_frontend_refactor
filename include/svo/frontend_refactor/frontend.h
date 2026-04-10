#pragma once

#include <memory>
#include <vector>
#include <opencv2/core/core.hpp>
#include <svo/common/types.h>
#include <svo/common/transformation.h>
#include <svo/common/camera.h>

namespace svo {

// Forward declarations of internal components
class Map;
class Reprojector;
class PoseOptimizer;
class SparseImgAlign;
class DepthFilter;
struct DetectorOptions;
struct DepthFilterOptions;
struct ReprojectorOptions;
struct InitializationOptions;

struct FrontendOptions {
  // Add relevant options here, e.g. thresholds, pyramid levels, etc.
  int max_n_features = 120;
  double kfselect_min_dist = 0.12;
  // ...
};

/**
 * @brief Standalone SVO Frontend.
 * Takes raw images and returns the estimated camera pose.
 */
class SvoFrontend {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  SvoFrontend(const CameraPtr& cam, const FrontendOptions& options);
  ~SvoFrontend();

  /**
   * @brief Process a new image.
   * @param img The raw grayscale image.
   * @param timestamp Timestamp in nanoseconds.
   * @return The estimated pose T_world_cam.
   */
  Transformation addImage(const cv::Mat& img, uint64_t timestamp);

  // Status and debugging
  bool isInitialized() const;
  size_t lastNumTrackedFeatures() const;

private:
  // Internal pipeline steps (Stage 1, 2, 3)
  void sparseImageAlignment();
  void projectMapInFrame();
  void optimizePose();
  
  // Mapping / Keyframe handling
  void makeKeyframe();

  CameraPtr cam_;
  FrontendOptions options_;
  
  std::shared_ptr<Map> map_;
  std::unique_ptr<SparseImgAlign> img_align_;
  std::unique_ptr<Reprojector> reprojector_;
  std::unique_ptr<PoseOptimizer> pose_optimizer_;
  std::unique_ptr<DepthFilter> depth_filter_;
  
  // State
  enum class State { kInitializing, kTracking, kLost };
  State state_ = State::kInitializing;
  
  std::shared_ptr<Frame> last_frame_;
  std::shared_ptr<Frame> new_frame_;
  Transformation T_world_cam_last_;
};

} // namespace svo
