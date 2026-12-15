#include "robot_core/RobotCore.hpp"

namespace robot_core {

std::unique_ptr<LineFollowerBrain> createBrain(const SystemConfig& config){
  auto detector = std::make_unique<OpenCvLineDetector>(config.detector);
  auto controller = std::make_unique<PidController>(config.pid);
  return std::make_unique<LineFollowerBrain>(std::move(detector), std::move(controller), config.brain);;
}

}