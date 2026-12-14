#pragma once
#include "robot_core/ISteeringController.hpp"
namespace robot_core {
struct PidConfig{
  double kp{0.0};
  double ki{0.0};
  double kd{0.0};
  double min_output{-1.0};
  double max_output{1.0};
};
class PidController final : public ISteeringController{
  public:
  explicit PidController(const PidConfig& config);
  double compute(double error, double dt) override;
  void reset() override;

  private:
  PidConfig config_;
  double integral_{0.0};
  double prev_error_{0.0};
  bool has_prev_error_{false};
};

}// namespace robot_core