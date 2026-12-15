#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "robot_core/OpenCvLineDetector.hpp"
#include "../include/robot_core/OpenCvLineDetector.hpp"

namespace robot_core {
namespace {

constexpr int kWidth = 640;
constexpr int kHeight = 480;
constexpr double kTol = 0.02;

cv::Mat makeWhiteFrame() {
    return cv::Mat(kHeight, kWidth, CV_8UC3, cv::Scalar(255, 255, 255));
}

TEST(OpenCvLineDetectorTest, ConstructorRejectsInvalidConfig) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    {
        DetectorConfig cfg{};
        cfg.binary_threshold = -1;
        EXPECT_THROW(static_cast<void>(OpenCvLineDetector(cfg)), std::invalid_argument);
    }
    {
        DetectorConfig cfg{};
        cfg.binary_threshold = 256;
        EXPECT_THROW(static_cast<void>(OpenCvLineDetector(cfg)), std::invalid_argument);
    }
    {
        DetectorConfig cfg{};
        cfg.roi_top_ratio = -0.1;
        EXPECT_THROW(static_cast<void>(OpenCvLineDetector(cfg)), std::invalid_argument);
    }
    {
        DetectorConfig cfg{};
        cfg.roi_top_ratio = 1.0;
        EXPECT_THROW(static_cast<void>(OpenCvLineDetector(cfg)), std::invalid_argument);
    }
    {
        DetectorConfig cfg{};
        cfg.roi_top_ratio = nan;
        EXPECT_THROW(static_cast<void>(OpenCvLineDetector(cfg)), std::invalid_argument);
    }
    {
        DetectorConfig cfg{};
        cfg.min_area_pixels = -1.0;
        EXPECT_THROW(static_cast<void>(OpenCvLineDetector(cfg)), std::invalid_argument);
    }
    {
        DetectorConfig cfg{};
        cfg.min_area_pixels = inf;
        EXPECT_THROW(static_cast<void>(OpenCvLineDetector(cfg)), std::invalid_argument);
    }
}

TEST(OpenCvLineDetectorTest, EmptyFrameReturnsNotFound) {
    OpenCvLineDetector detector;

    const LineObservation obs = detector.detect(cv::Mat{});

    EXPECT_FALSE(obs.found);
    EXPECT_DOUBLE_EQ(obs.lateral_error, 0.0);
}

TEST(OpenCvLineDetectorTest, BlankFrameAndSmallNoiseReturnNotFound) {
    OpenCvLineDetector detector;

    const cv::Mat blank = makeWhiteFrame();
    const LineObservation blank_obs = detector.detect(blank);
    EXPECT_FALSE(blank_obs.found);
    EXPECT_DOUBLE_EQ(blank_obs.lateral_error, 0.0);

    cv::Mat noisy = makeWhiteFrame();
    cv::rectangle(noisy, cv::Rect(300, 350, 5, 5), cv::Scalar(0, 0, 0), cv::FILLED);
    const LineObservation noisy_obs = detector.detect(noisy);
    EXPECT_FALSE(noisy_obs.found);
    EXPECT_DOUBLE_EQ(noisy_obs.lateral_error, 0.0);
}

TEST(OpenCvLineDetectorTest, CenteredLineHasZeroError) {
    OpenCvLineDetector detector;

    cv::Mat frame = makeWhiteFrame();
    cv::rectangle(frame, cv::Rect(300, 300, 40, 180), cv::Scalar(0, 0, 0), cv::FILLED);

    const LineObservation obs = detector.detect(frame);

    EXPECT_TRUE(obs.found);
    EXPECT_NEAR(obs.lateral_error, 0.0, kTol);
}

TEST(OpenCvLineDetectorTest, LeftAndRightLinesProduceSignedErrors) {
    OpenCvLineDetector detector;

    cv::Mat left_frame = makeWhiteFrame();
    cv::rectangle(left_frame, cv::Rect(140, 300, 40, 180), cv::Scalar(0, 0, 0), cv::FILLED);
    const LineObservation left_obs = detector.detect(left_frame);
    EXPECT_TRUE(left_obs.found);
    EXPECT_NEAR(left_obs.lateral_error, 0.5, kTol);

    cv::Mat right_frame = makeWhiteFrame();
    cv::rectangle(right_frame, cv::Rect(460, 300, 40, 180), cv::Scalar(0, 0, 0), cv::FILLED);
    const LineObservation right_obs = detector.detect(right_frame);
    EXPECT_TRUE(right_obs.found);
    EXPECT_NEAR(right_obs.lateral_error, -0.5, kTol);
}

TEST(OpenCvLineDetectorTest, IgnoresBlackRegionsAboveRoi) {
    OpenCvLineDetector detector;

    cv::Mat frame = makeWhiteFrame();
    cv::rectangle(frame, cv::Rect(280, 0, 80, 100), cv::Scalar(0, 0, 0), cv::FILLED);

    const LineObservation obs = detector.detect(frame);

    EXPECT_FALSE(obs.found);
    EXPECT_DOUBLE_EQ(obs.lateral_error, 0.0);
}

}  // namespace
}  // namespace robot_core
