#pragma once
#include "robot_core/ILineDetector.hpp"
#include "ILineDetector.hpp"
namespace robot_core {

struct DetectorConfig{
  int binary_threshold{80};
  double roi_top_ratio{0.6};
  double min_area_pixels{100.0};
};
class OpenCvLineDetector final : public ILineDetector{
  public:
  explicit OpenCvLineDetector(const DetectorConfig& config = {});
  LineObservation detect(const cv::Mat& frame) override;

  private:
  DetectorConfig config_;
};

}