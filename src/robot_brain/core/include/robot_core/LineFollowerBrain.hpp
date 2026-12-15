#pragma once
#include <memory>
#include <opencv2/core.hpp>
#include "robot_core/ILineDetector.hpp"
#include "robot_core/ISteeringController.hpp"
#include "robot_core/Types.hpp"
namespace robot_core {
  class LineFollowerBrain{
    public:
    LineFollowerBrain(
      std::unique_ptr<ILineDetector> detector,
      std::unique_ptr<ISteeringController> controller,
      const BrainConfig& config = {});

    RobotCommand step(const cv::Mat& frame, double dt);
    RobotState state() const noexcept;
    void reset();

    private:
    std::unique_ptr<ILineDetector> detector_;
    std::unique_ptr<ISteeringController> controller_;
    BrainConfig config_;
    RobotState state_{RobotState::STOPPED};

  };

}