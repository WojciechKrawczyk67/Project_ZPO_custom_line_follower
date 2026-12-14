#include <gtest/gtest.h>

#include "robot_core/PidController.hpp"

namespace robot_core {
namespace {

constexpr double kTol = 1e-9;

TEST(PidControllerTest, ProportionalOnly) {
    PidConfig cfg{};
    cfg.kp = 2.0;
    cfg.min_output = -1.0;
    cfg.max_output = 1.0;

    PidController pid(cfg);

    EXPECT_NEAR(pid.compute(0.3, 0.1), 0.6, kTol);
    EXPECT_NEAR(pid.compute(-0.3, 0.1), -0.6, kTol);
}

TEST(PidControllerTest, IntegralAccumulation) {
    PidConfig cfg{};
    cfg.ki = 1.0;
    cfg.min_output = -1.0;
    cfg.max_output = 1.0;

    PidController pid(cfg);

    EXPECT_NEAR(pid.compute(0.5, 0.2), 0.1, kTol);
    EXPECT_NEAR(pid.compute(0.5, 0.2), 0.2, kTol);
}

TEST(PidControllerTest, DerivativeWithoutInitialKick) {
    PidConfig cfg{};
    cfg.kd = 0.5;
    cfg.min_output = -10.0;
    cfg.max_output = 10.0;

    PidController pid(cfg);

    EXPECT_NEAR(pid.compute(1.0, 0.1), 0.0, kTol);
    EXPECT_NEAR(pid.compute(1.5, 0.1), 2.5, kTol);
    EXPECT_NEAR(pid.compute(1.5, 0.1), 0.0, kTol);
}

}  // namespace
}  // namespace robot_core
