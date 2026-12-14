#include "../include/robot_core/PidController.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace robot_core {
PidController::PidController(const PidConfig& config){
  if (std::isfinite(config.kd) &&
      std::isfinite(config.ki) &&
      std::isfinite(config.kp) &&
      std::isfinite(config.max_output) &&
      std::isfinite(config.min_output) &&
      config.kd >= 0.0 &&
      config.ki >= 0.0 &&
      config.kp >= 0.0 &&
      config.min_output >= config.max_output){
    config_ = config;
  } else{
    throw std::invalid_argument("Któryś z argumentów w config jest niepoprawny");
  }
}

double PidController::compute(double error, double dt){
  if(dt <= 0.0 || !std::isfinite(dt) || ~std::isfinite(error)){
    return 0.0;
  } else{
    double p = config_.kp * error;

    double d{0};
    if(has_prev_error_){
      d = config_.kd * (error - prev_error_)/ dt;
    } else {
      has_prev_error_ = true;
    }
    prev_error_ = error;

    double candidate_integral = integral_ + error * dt;
    double raw_output = p + config_.ki * candidate_integral + d;
    bool saturating_high = (raw_output > config_.max_output) && (error > 0.0);
    bool saturating_low = (raw_output < config_.min_output) && (error < 0.0);
    if(!saturating_high && !saturating_low){
      integral_ = candidate_integral;
    }
    return std::clamp(raw_output, config_.min_output, config_.max_output);
  }
}
void PidController::reset(){
  integral_ = 0.0;
  prev_error_ = 0.0;
  has_prev_error_ = false;
}

}// namespace robot_core