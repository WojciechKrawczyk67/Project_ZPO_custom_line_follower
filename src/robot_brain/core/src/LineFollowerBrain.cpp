#include "robot_core/LineFollowerBrain.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace robot_core {
LineFollowerBrain::LineFollowerBrain(std::unique_ptr<ILineDetector> detector,
  std::unique_ptr<ISteeringController> controller,
  const BrainConfig& config){
  if(detector == nullptr || controller == nullptr){
    throw std::invalid_argument("Pusty wskaźnik");
  }
  if (!std::isfinite(config.cruise_speed) || config.cruise_speed < 0.0 ||
    !std::isfinite(config.max_steering_angle) || config.max_steering_angle <= 0.0){
    throw std::invalid_argument("Nieprawidłowy config");
  }
  detector_ = std::move(detector);
  controller_ = std::move(controller);
  config_ = config;
}

RobotCommand LineFollowerBrain::step(const cv::Mat& frame, double dt){
  if(dt <= 0.0 || !std::isfinite(dt)){
    controller_->reset();
    state_ = RobotState::STOPPED;
    return {0.0, 0.0, state_};
  }
  const LineObservation obs = detector_->detect(frame);
  if (!obs.found || !std::isfinite(obs.lateral_error)){
    controller_->reset();
    state_ = RobotState::STOPPED;
    return {0.0, 0.0, state_};
  }
  const double raw_steer = controller_->compute(obs.lateral_error, dt);
  if(!std::isfinite(raw_steer)){
    controller_->reset();
    state_ = RobotState::STOPPED;
    return {0.0, 0.0, state_};
  }
  double steering_angle = std::clamp(raw_steer,-config_.max_steering_angle, config_.max_steering_angle);
  state_ = RobotState::FOLLOWING;
  return {config_.cruise_speed, steering_angle, state_};
}

RobotState LineFollowerBrain::state() const noexcept{
  return state_;
}

void LineFollowerBrain::reset(){
  controller_->reset();
  state_ = RobotState::STOPPED;
}

      
  

}