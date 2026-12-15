#pragma once
#include <memory>
#include "robot_core/LineFollowerBrain.hpp"
#include "robot_core/OpenCvLineDetector.hpp"
#include "robot_core/PidController.hpp"
#include "robot_core/Types.hpp"
namespace robot_core {
struct SystemConfig{
  BrainConfig brain{};
  DetectorConfig detector{};
  PidConfig pid{};
};

std::unique_ptr<LineFollowerBrain> createBrain(const SystemConfig& config);

}