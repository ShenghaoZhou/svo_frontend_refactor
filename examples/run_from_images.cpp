#include <svo/frontend_refactor/frontend.h>
#include <vikit/cameras/camera_factory.h>
#include <opencv2/opencv.hpp>
#include <iostream>

int main(int argc, char** argv)
{
  // 1. Initialize Camera model (simplified)
  // In a real scenario, you would load these from a file.
  Eigen::VectorXd intrinsics(4);
  intrinsics << 315.5, 315.5, 376.0, 240.0;
  svo::CameraPtr cam = vk::cameras::factory::makePinholeCamera(intrinsics, 752, 480);
  
  // 2. Initialize Frontend
  svo::FrontendOptions options;
  svo::SvoFrontend frontend(cam, options);
  
  // 3. Loop through images
  // For this example, we assume images are provided via command line.
  for (int i = 1; i < argc; ++i)
  {
    cv::Mat img = cv::imread(argv[i], cv::IMREAD_GRAYSCALE);
    if (img.empty()) continue;
    
    uint64_t timestamp = i * 100000000; // Fake timestamp
    
    // Process image and get pose
    svo::Transformation T_world_cam = frontend.addImage(img, timestamp);
    
    std::cout << "Image " << i << " - Position: " 
              << T_world_cam.getPosition().transpose() << std::endl;
  }
  
  return 0;
}
