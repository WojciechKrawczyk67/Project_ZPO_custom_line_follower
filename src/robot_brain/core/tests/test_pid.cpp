#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>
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


TEST(PidControllerTest, ConstructorRejectsInvalidConfig) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    {
        PidConfig cfg{};
        cfg.kp = -0.1;
        EXPECT_THROW(static_cast<void>(PidController(cfg)), std::invalid_argument);
    }
    {
        PidConfig cfg{};
        cfg.ki = -0.1;
        EXPECT_THROW(static_cast<void>(PidController(cfg)), std::invalid_argument);
    }
    {
        PidConfig cfg{};
        cfg.kd = -0.1;
        EXPECT_THROW(static_cast<void>(PidController(cfg)), std::invalid_argument);
    }
    {
        PidConfig cfg{};
        cfg.min_output = 1.0;
        cfg.max_output = 1.0;
        EXPECT_THROW(static_cast<void>(PidController(cfg)), std::invalid_argument);
    }
    {
        PidConfig cfg{};
        cfg.min_output = 2.0;
        cfg.max_output = 1.0;
        EXPECT_THROW(static_cast<void>(PidController(cfg)), std::invalid_argument);
    }
    {
        PidConfig cfg{};
        cfg.kp = nan;
        EXPECT_THROW(static_cast<void>(PidController(cfg)), std::invalid_argument);
    }
    {
        PidConfig cfg{};
        cfg.max_output = inf;
        EXPECT_THROW(static_cast<void>(PidController(cfg)), std::invalid_argument);
    }
}

TEST(PidControllerTest, SaturationAndAntiWindup) {
    PidConfig cfg{};
    cfg.ki = 1.0;
    cfg.min_output = -1.0;
    cfg.max_output = 1.0;

    PidController pid(cfg);

    double output = 0.0;
    for (int i = 0; i < 10; ++i) {
        output = pid.compute(0.5, 0.5);
    }
    EXPECT_NEAR(output, 1.0, kTol);

    // Bez anti-windup calka wynosilaby 2.5 i wyjscie nadal staloby na 1.0
    EXPECT_NEAR(pid.compute(-0.5, 0.5), 0.75, kTol);
}

TEST(PidControllerTest, InvalidInputsReturnZeroAndPreserveState) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    PidConfig cfg{};
    cfg.ki = 1.0;
    cfg.min_output = -10.0;
    cfg.max_output = 10.0;

    PidController pid(cfg);

    EXPECT_NEAR(pid.compute(0.5, 0.5), 0.25, kTol);

    EXPECT_NEAR(pid.compute(1.0, 0.0), 0.0, kTol);
    EXPECT_NEAR(pid.compute(1.0, -0.1), 0.0, kTol);
    EXPECT_NEAR(pid.compute(nan, 0.1), 0.0, kTol);
    EXPECT_NEAR(pid.compute(1.0, nan), 0.0, kTol);
    EXPECT_NEAR(pid.compute(inf, 0.1), 0.0, kTol);

    EXPECT_NEAR(pid.compute(0.0, 0.5), 0.25, kTol);
}

TEST(PidControllerTest, ResetClearsIntegralAndDerivativeHistory) {
    {
        PidConfig cfg{};
        cfg.ki = 1.0;
        cfg.min_output = -10.0;
        cfg.max_output = 10.0;

        PidController pid(cfg);
        EXPECT_NEAR(pid.compute(1.0, 0.5), 0.5, kTol);

        pid.reset();
        EXPECT_NEAR(pid.compute(0.0, 0.5), 0.0, kTol);
    }
    {
        PidConfig cfg{};
        cfg.kd = 1.0;
        cfg.min_output = -10.0;
        cfg.max_output = 10.0;

        PidController pid(cfg);
        EXPECT_NEAR(pid.compute(0.0, 0.1), 0.0, kTol);
        EXPECT_NEAR(pid.compute(0.5, 0.1), 5.0, kTol);

        pid.reset();
        EXPECT_NEAR(pid.compute(5.0, 0.1), 0.0, kTol);
    }
}

}  // namespace
}  // namespace robot_core
