#pragma once
namespace robot_core{
class ISteeringController {
  public:
  virtual ~ISteeringController() = default;
  virtual double compute(double error, double dt) = 0;
  virtual void reset() = 0;
};
    
} // namespace robot_core
