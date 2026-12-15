#pragma once
#include <opencv2/core.hpp>
#include "Types.hpp"
#include "robot_core/Types.hpp"

namespace robot_core {

class ILineDetector{
  public:
  virtual ~ILineDetector() = default;
  virtual LineObservation detect(const cv::Mat& frame) = 0;
};

}