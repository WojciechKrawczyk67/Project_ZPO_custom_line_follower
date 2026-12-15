#pragma once
namespace robot_core {
enum class RobotState {FOLLOWING, STOPPED};

struct LineObservation{
  bool found{false};
  double lateral_error{0.0};
};

struct RobotCommand{
  double linear_velocity{0.0};
  double steering_angle{0.0};
  RobotState state{RobotState::STOPPED};
};

struct BrainConfig{
  double cruise_speed{0.5};
  double max_steering_angle{0.6};
};
}