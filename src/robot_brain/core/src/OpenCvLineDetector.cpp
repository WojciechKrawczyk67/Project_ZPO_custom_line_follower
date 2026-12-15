#include "robot_core/OpenCvLineDetector.hpp"
#include "../include/robot_core/OpenCvLineDetector.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <opencv2/imgproc.hpp>
namespace robot_core {
OpenCvLineDetector::OpenCvLineDetector(const DetectorConfig& config){
  if(config.binary_threshold < 0 || config.binary_threshold > 255 ||
    !std::isfinite(config.roi_top_ratio) || config.roi_top_ratio < 0.0 || 
    config.roi_top_ratio >= 1.0 || !std::isfinite(config.min_area_pixels) || 
    config.min_area_pixels < 0.0){
    throw std::invalid_argument("Niepraawidłowy argument");
  } else{
    config_ = config;
  }
}

LineObservation OpenCvLineDetector::detect(const cv::Mat& frame){
  if(frame.empty() || frame.cols == 0 || frame.rows == 0){
    return {false, 0.0};
  }

  int roi_y = static_cast<int>(frame.rows * config_.roi_top_ratio);
  int roi_height = frame.rows - roi_y;
  if (roi_height <= 0){
    return {false, 0.0};
  } 

  cv::Mat roi = frame(cv::Rect(0, roi_y, frame.cols, roi_height));
  cv::Mat gray;
  switch(roi.channels()){
    case 3:
    cv::cvtColor(roi, gray, cv::COLOR_BGR2GRAY);
    break;
    case 1:
    gray = roi;
    break;
    default:
    return {false, 0.0};
  }

  cv::Mat mask;
  cv::threshold(gray, mask, config_.binary_threshold, 255, cv::THRESH_BINARY_INV);
  cv::Moments m = cv::moments(mask, true);
  if (m.m00 == 0.0 || m.m00 < config_.min_area_pixels){
    return {false, 0.0};
  }

  double c_x = m.m10/m.m00;
  double center_x = frame.cols/2;

  double error = std::clamp(center_x - c_x/ center_x, -1.0, 0.0);
  
  return {true, error};
}

}
