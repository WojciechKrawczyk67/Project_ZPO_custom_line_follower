#include "robot_core/RobotCore.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <cmath>
#include <memory>
#include <string>
#include <stdexcept>


class LineFollowerNode : public rclcpp::Node{
  private:
  std::unique_ptr<robot_core::LineFollowerBrain> brain_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  double wheelbase_{0.36};
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  bool has_last_stamp_{false};

  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    rclcpp::Time current_stamp(msg->header.stamp);
    if (current_stamp.nanoseconds() == 0) {
        current_stamp = this->now();
    }

    if (!has_last_stamp_) {
        last_stamp_ = current_stamp;
        has_last_stamp_ = true;
        return;
    }

    const double dt = (current_stamp - last_stamp_).seconds();
    last_stamp_ = current_stamp;

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Blad konwersji obrazu cv_bridge: %s", e.what());
        return;
    }

    const robot_core::RobotCommand cmd = brain_->step(cv_ptr->image, dt);

    geometry_msgs::msg::TwistStamped out;
    out.header.stamp = this->now();
    out.header.frame_id = "base_link";
    out.twist.linear.x = cmd.linear_velocity;
    out.twist.angular.z = (cmd.linear_velocity / wheelbase_) * std::tan(cmd.steering_angle);

    cmd_pub_->publish(out);
  }

  public:
  LineFollowerNode() : Node("line_follower_node") {
    const auto camera_topic =
        this->declare_parameter<std::string>("camera_topic", "/camera/image_raw/image_color");
    const auto cmd_vel_topic =
        this->declare_parameter<std::string>("cmd_vel_topic", "/ackermann_controller/reference");

    wheelbase_ = this->declare_parameter<double>("wheelbase", 0.36);
    if (!std::isfinite(wheelbase_) || wheelbase_ <= 0.0) {
        throw std::invalid_argument("Parametr wheelbase musi byc dodatni");
    }

    robot_core::SystemConfig cfg{};
    cfg.brain.cruise_speed = this->declare_parameter<double>("cruise_speed", 0.4);
    cfg.brain.max_steering_angle = this->declare_parameter<double>("max_steering_angle", 0.6);

    cfg.pid.kp = this->declare_parameter<double>("kp", 0.8);
    cfg.pid.ki = this->declare_parameter<double>("ki", 0.0);
    cfg.pid.kd = this->declare_parameter<double>("kd", 0.1);
    cfg.pid.min_output = -cfg.brain.max_steering_angle;
    cfg.pid.max_output = cfg.brain.max_steering_angle;

    cfg.detector.binary_threshold = this->declare_parameter<int>("binary_threshold", 80);
    cfg.detector.roi_top_ratio = this->declare_parameter<double>("roi_top_ratio", 0.6);
    cfg.detector.min_area_pixels = this->declare_parameter<double>("min_area_pixels", 100.0);

    brain_ = robot_core::createBrain(cfg);

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(cmd_vel_topic, 10);
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        camera_topic,
        rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
            this->onImage(msg);
        });

    RCLCPP_INFO(
        this->get_logger(),
        "LineFollowerNode uruchomiony (camera: %s, cmd: %s)",
        camera_topic.c_str(),
        cmd_vel_topic.c_str());
  }

  



};



int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    try {
        auto node = std::make_shared<LineFollowerNode>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_FATAL(
            rclcpp::get_logger("line_follower_node"),
            "Blad inicjalizacji wezla: %s",
            e.what());
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        return 1;
    }

    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return 0;
}
