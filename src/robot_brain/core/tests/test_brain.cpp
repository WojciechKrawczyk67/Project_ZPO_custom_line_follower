#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "robot_core/RobotCore.hpp"

namespace robot_core {
namespace {

using ::testing::_;
using ::testing::DoubleNear;
using ::testing::Return;

constexpr double kTol = 1e-9;

class MockLineDetector : public ILineDetector {
public:
    MOCK_METHOD(LineObservation, detect, (const cv::Mat& frame), (override));
};

class MockSteeringController : public ISteeringController {
public:
    MOCK_METHOD(double, compute, (double error, double dt), (override));
    MOCK_METHOD(void, reset, (), (override));
};

cv::Mat makeWhiteFrame() {
    return cv::Mat(480, 640, CV_8UC3, cv::Scalar(255, 255, 255));
}

TEST(LineFollowerBrainTest, ConstructorRejectsInvalidArguments) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    EXPECT_THROW(
        static_cast<void>(LineFollowerBrain(
            nullptr, std::make_unique<MockSteeringController>(), BrainConfig{})),
        std::invalid_argument);

    EXPECT_THROW(
        static_cast<void>(LineFollowerBrain(
            std::make_unique<MockLineDetector>(), nullptr, BrainConfig{})),
        std::invalid_argument);

    {
        BrainConfig cfg{};
        cfg.cruise_speed = -0.1;
        EXPECT_THROW(
            static_cast<void>(LineFollowerBrain(
                std::make_unique<MockLineDetector>(),
                std::make_unique<MockSteeringController>(),
                cfg)),
            std::invalid_argument);
    }
    {
        BrainConfig cfg{};
        cfg.cruise_speed = nan;
        EXPECT_THROW(
            static_cast<void>(LineFollowerBrain(
                std::make_unique<MockLineDetector>(),
                std::make_unique<MockSteeringController>(),
                cfg)),
            std::invalid_argument);
    }
    {
        BrainConfig cfg{};
        cfg.max_steering_angle = 0.0;
        EXPECT_THROW(
            static_cast<void>(LineFollowerBrain(
                std::make_unique<MockLineDetector>(),
                std::make_unique<MockSteeringController>(),
                cfg)),
            std::invalid_argument);
    }
    {
        BrainConfig cfg{};
        cfg.max_steering_angle = -0.5;
        EXPECT_THROW(
            static_cast<void>(LineFollowerBrain(
                std::make_unique<MockLineDetector>(),
                std::make_unique<MockSteeringController>(),
                cfg)),
            std::invalid_argument);
    }
    {
        BrainConfig cfg{};
        cfg.max_steering_angle = inf;
        EXPECT_THROW(
            static_cast<void>(LineFollowerBrain(
                std::make_unique<MockLineDetector>(),
                std::make_unique<MockSteeringController>(),
                cfg)),
            std::invalid_argument);
    }
}

TEST(LineFollowerBrainTest, FollowsLineAndForwardsErrorToController) {
    auto detector = std::make_unique<MockLineDetector>();
    auto controller = std::make_unique<MockSteeringController>();
    auto* det_ptr = detector.get();
    auto* ctrl_ptr = controller.get();

    BrainConfig cfg{};
    cfg.cruise_speed = 0.5;
    cfg.max_steering_angle = 0.6;

    LineFollowerBrain brain(std::move(detector), std::move(controller), cfg);

    EXPECT_CALL(*det_ptr, detect(_))
        .WillOnce(Return(LineObservation{true, 0.25}));
    EXPECT_CALL(*ctrl_ptr, compute(DoubleNear(0.25, kTol), DoubleNear(0.05, kTol)))
        .WillOnce(Return(0.3));
    EXPECT_CALL(*ctrl_ptr, reset()).Times(0);

    const RobotCommand cmd = brain.step(cv::Mat{}, 0.05);

    EXPECT_EQ(cmd.state, RobotState::FOLLOWING);
    EXPECT_EQ(brain.state(), RobotState::FOLLOWING);
    EXPECT_NEAR(cmd.linear_velocity, 0.5, kTol);
    EXPECT_NEAR(cmd.steering_angle, 0.3, kTol);
}

TEST(LineFollowerBrainTest, ClampsSteeringAngleToMaxLimit) {
    auto detector = std::make_unique<MockLineDetector>();
    auto controller = std::make_unique<MockSteeringController>();
    auto* det_ptr = detector.get();
    auto* ctrl_ptr = controller.get();

    BrainConfig cfg{};
    cfg.cruise_speed = 0.4;
    cfg.max_steering_angle = 0.6;

    LineFollowerBrain brain(std::move(detector), std::move(controller), cfg);

    EXPECT_CALL(*det_ptr, detect(_))
        .WillRepeatedly(Return(LineObservation{true, 0.8}));
    EXPECT_CALL(*ctrl_ptr, compute(_, _))
        .WillOnce(Return(5.0))
        .WillOnce(Return(-5.0));
    EXPECT_CALL(*ctrl_ptr, reset()).Times(0);

    const RobotCommand cmd_high = brain.step(cv::Mat{}, 0.05);
    EXPECT_EQ(cmd_high.state, RobotState::FOLLOWING);
    EXPECT_NEAR(cmd_high.linear_velocity, 0.4, kTol);
    EXPECT_NEAR(cmd_high.steering_angle, 0.6, kTol);

    const RobotCommand cmd_low = brain.step(cv::Mat{}, 0.05);
    EXPECT_EQ(cmd_low.state, RobotState::FOLLOWING);
    EXPECT_NEAR(cmd_low.linear_velocity, 0.4, kTol);
    EXPECT_NEAR(cmd_low.steering_angle, -0.6, kTol);
}


TEST(LineFollowerBrainTest, StopsAndResetsControllerWhenLineLost) {
    auto detector = std::make_unique<MockLineDetector>();
    auto controller = std::make_unique<MockSteeringController>();
    auto* det_ptr = detector.get();
    auto* ctrl_ptr = controller.get();

    LineFollowerBrain brain(std::move(detector), std::move(controller), BrainConfig{});

    EXPECT_CALL(*det_ptr, detect(_))
        .WillOnce(Return(LineObservation{false, 0.0}));
    EXPECT_CALL(*ctrl_ptr, compute(_, _)).Times(0);
    EXPECT_CALL(*ctrl_ptr, reset()).Times(1);

    const RobotCommand cmd = brain.step(cv::Mat{}, 0.05);

    EXPECT_EQ(cmd.state, RobotState::STOPPED);
    EXPECT_EQ(brain.state(), RobotState::STOPPED);
    EXPECT_DOUBLE_EQ(cmd.linear_velocity, 0.0);
    EXPECT_DOUBLE_EQ(cmd.steering_angle, 0.0);
}

TEST(LineFollowerBrainTest, StopsAndResetsControllerOnInvalidDt) {
    const double nan = std::numeric_limits<double>::quiet_NaN();

    auto detector = std::make_unique<MockLineDetector>();
    auto controller = std::make_unique<MockSteeringController>();
    auto* det_ptr = detector.get();
    auto* ctrl_ptr = controller.get();

    LineFollowerBrain brain(std::move(detector), std::move(controller), BrainConfig{});

    EXPECT_CALL(*det_ptr, detect(_)).Times(0);
    EXPECT_CALL(*ctrl_ptr, compute(_, _)).Times(0);
    EXPECT_CALL(*ctrl_ptr, reset()).Times(3);

    for (const double invalid_dt : {0.0, -0.1, nan}) {
        const RobotCommand cmd = brain.step(cv::Mat{}, invalid_dt);
        EXPECT_EQ(cmd.state, RobotState::STOPPED);
        EXPECT_EQ(brain.state(), RobotState::STOPPED);
        EXPECT_DOUBLE_EQ(cmd.linear_velocity, 0.0);
        EXPECT_DOUBLE_EQ(cmd.steering_angle, 0.0);
    }
}

TEST(LineFollowerBrainTest, CreateBrainFacadeIntegratesRealComponents) {
    SystemConfig cfg{};
    cfg.brain.cruise_speed = 0.5;
    cfg.brain.max_steering_angle = 0.6;
    cfg.pid.kp = 1.0;
    cfg.pid.min_output = -1.0;
    cfg.pid.max_output = 1.0;

    auto brain = createBrain(cfg);
    ASSERT_NE(brain, nullptr);

    const RobotCommand stop_cmd = brain->step(makeWhiteFrame(), 0.05);
    EXPECT_EQ(stop_cmd.state, RobotState::STOPPED);
    EXPECT_DOUBLE_EQ(stop_cmd.linear_velocity, 0.0);
    EXPECT_DOUBLE_EQ(stop_cmd.steering_angle, 0.0);

    cv::Mat left_line = makeWhiteFrame();
    cv::rectangle(left_line, cv::Rect(140, 300, 40, 180), cv::Scalar(0, 0, 0), cv::FILLED);

    const RobotCommand follow_cmd = brain->step(left_line, 0.05);
    EXPECT_EQ(follow_cmd.state, RobotState::FOLLOWING);
    EXPECT_NEAR(follow_cmd.linear_velocity, 0.5, kTol);
    EXPECT_GT(follow_cmd.steering_angle, 0.0);
    EXPECT_LE(follow_cmd.steering_angle, 0.6);
}

TEST(LineFollowerBrainTest, ResetResetsControllerWithoutDestroyingIt) {
    auto detector = std::make_unique<MockLineDetector>();
    auto controller = std::make_unique<MockSteeringController>();
    auto* det_ptr = detector.get();
    auto* ctrl_ptr = controller.get();

    BrainConfig cfg{};
    cfg.cruise_speed = 0.4;
    cfg.max_steering_angle = 0.6;

    LineFollowerBrain brain(std::move(detector), std::move(controller), cfg);

    EXPECT_CALL(*det_ptr, detect(_))
        .WillOnce(Return(LineObservation{true, 0.2}))
        .WillOnce(Return(LineObservation{true, 0.3}));
    EXPECT_CALL(*ctrl_ptr, compute(DoubleNear(0.2, kTol), DoubleNear(0.05, kTol)))
        .WillOnce(Return(0.15));
    EXPECT_CALL(*ctrl_ptr, reset()).Times(1);
    EXPECT_CALL(*ctrl_ptr, compute(DoubleNear(0.3, kTol), DoubleNear(0.05, kTol)))
        .WillOnce(Return(0.25));

    const RobotCommand first_cmd = brain.step(cv::Mat{}, 0.05);
    EXPECT_EQ(first_cmd.state, RobotState::FOLLOWING);

    brain.reset();
    EXPECT_EQ(brain.state(), RobotState::STOPPED);

    const RobotCommand after_reset_cmd = brain.step(cv::Mat{}, 0.05);
    EXPECT_EQ(after_reset_cmd.state, RobotState::FOLLOWING);
    EXPECT_NEAR(after_reset_cmd.linear_velocity, 0.4, kTol);
    EXPECT_NEAR(after_reset_cmd.steering_angle, 0.25, kTol);
}


}  // namespace
}  // namespace robot_core
