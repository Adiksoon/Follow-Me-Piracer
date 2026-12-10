#include <algorithm>
#include <cmath>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

class AckermannTwistAdapter final : public rclcpp::Node
{
public:
  AckermannTwistAdapter()
  : Node("ackermann_twist_adapter")
  {
    wheelbase_m_ = declare_parameter<double>("wheelbase_m", 0.155);
    command_timeout_s_ = declare_parameter<double>("command_timeout_s", 0.5);
    require_behavior_owner_ = declare_parameter<bool>("require_behavior_owner", false);
    if (!std::isfinite(command_timeout_s_) || command_timeout_s_ <= 0.0) {
      throw std::invalid_argument("command_timeout_s must be finite and greater than zero");
    }

    physical_output_ = declare_parameter<bool>("physical_output", false);
    if (physical_output_) {
      multi_goal_search_ = declare_parameter<bool>("multi_goal_search", false);
      physical_speed_mps_ = declare_parameter<double>("physical_speed_mps", 0.0);
      physical_duty_ = declare_parameter<double>("physical_duty", 0.0);
      physical_min_duty_ = declare_parameter<double>("physical_min_duty", 0.0);
      left_curvature_ = declare_parameter<double>("left_curvature", 0.0);
      right_curvature_ = declare_parameter<double>("right_curvature", 0.0);
      left_us_ = declare_parameter<double>("left_us", 0.0);
      center_us_ = declare_parameter<double>("center_us", 0.0);
      right_us_ = declare_parameter<double>("right_us", 0.0);
      if (!std::isfinite(physical_speed_mps_) || physical_speed_mps_ <= 0.0 ||
        physical_speed_mps_ > 0.20 ||
        !std::isfinite(physical_duty_) || physical_duty_ <= 0.0 || physical_duty_ > 0.25 ||
        !std::isfinite(physical_min_duty_) || physical_min_duty_ < 0.0 ||
        physical_min_duty_ > physical_duty_ ||
        !std::isfinite(left_curvature_) || left_curvature_ <= 0.0 ||
        !std::isfinite(right_curvature_) || right_curvature_ >= 0.0 ||
        !std::isfinite(left_us_) || !std::isfinite(center_us_) || !std::isfinite(right_us_) ||
        left_us_ < 550.0 || left_us_ >= center_us_ || center_us_ >= right_us_ || right_us_ > 1250.0 ||
        require_behavior_owner_)
      {
        throw std::invalid_argument("Invalid physical PiRacer actuator calibration or owner mode");
      }
      actuator_publisher_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
        "actuator_setpoint", 1);
    } else {
      command_publisher_ = create_publisher<geometry_msgs::msg::Twist>("ackermann_cmd_vel", 10);
    }
    if (physical_output_) {
      command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 1,
        [this](geometry_msgs::msg::Twist::ConstSharedPtr input) {accept_physical_command(*input);});
    } else {
      configure_behavior_inputs();
    }
    timeout_timer_ = create_wall_timer(
      std::chrono::milliseconds(physical_output_ ? 10 : 50),
      [this]()
      {
        if (!command_expired() || command_timed_out_) {
          return;
        }
        publish_stop();
        command_timed_out_ = true;
        RCLCPP_WARN(
          get_logger(), "No cmd_vel received for %.2f s; publishing zero command",
          command_timeout_s_);
      });
  }

private:
  void configure_behavior_inputs()
  {
    command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr input)
      {
        if (!require_behavior_owner_ || command_owner_ == "search" || command_owner_ == "acquire") {
          accept_command(*input);
        }
      });
    follow_command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_follow", 10,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr input)
      {
        if (require_behavior_owner_ && command_owner_ == "follow") {
          accept_command(*input);
        }
      });
    command_owner_subscription_ = create_subscription<std_msgs::msg::String>(
      "/piracer/state/command_owner",
      rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr input)
      {
        if (!require_behavior_owner_) {
          return;
        }
        if (have_received_owner_ && input->data == command_owner_) {
          return;
        }
        command_owner_ = input->data;
        have_received_owner_ = true;
        have_received_command_ = false;
        command_timed_out_ = false;
        command_publisher_->publish(geometry_msgs::msg::Twist{});
      });
  }

  bool command_expired() const
  {
    return have_received_command_ && std::chrono::steady_clock::now() - last_command_time_ >
           std::chrono::duration<double>(command_timeout_s_);
  }

  void publish_actuators(double duty, double pulse_us)
  {
    // Private wire format: x is duty fraction, y is servo microseconds.
    // The source stamp prevents an old queued command from renewing motion.
    geometry_msgs::msg::Vector3Stamped setpoint;
    setpoint.header.stamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    setpoint.vector.x = duty;
    setpoint.vector.y = pulse_us;
    actuator_publisher_->publish(setpoint);
  }

  void publish_stop()
  {
    if (physical_output_) {
      physical_stopped_ = multi_goal_search_ || have_received_command_;
      if (multi_goal_search_) {
        // The private multi-goal protocol reserves an unstamped zero for latched faults.
        actuator_publisher_->publish(geometry_msgs::msg::Vector3Stamped{});
      } else {
        publish_actuators(0.0, 0.0);
      }
    } else {
      command_publisher_->publish(geometry_msgs::msg::Twist{});
    }
  }

  void accept_physical_command(const geometry_msgs::msg::Twist & input)
  {
    const double speed_mps = input.linear.x;
    if (multi_goal_search_ && !physical_stopped_ && !command_expired() &&
      input == geometry_msgs::msg::Twist{})
    {
      have_received_command_ = false;
      publish_actuators(0.0, 0.0);
      return;
    }
    if (physical_stopped_ || command_expired() || !std::isfinite(speed_mps) ||
      speed_mps <= 0.0 || speed_mps > physical_speed_mps_ || !std::isfinite(input.angular.z) ||
      input.linear.y != 0.0 || input.linear.z != 0.0 ||
      input.angular.x != 0.0 || input.angular.y != 0.0)
    {
      publish_stop();
      return;
    }

    // Curvature is the change in heading per meter traveled.
    const double curvature_per_m = input.angular.z / speed_mps;
    if (curvature_per_m < right_curvature_ || curvature_per_m > left_curvature_) {
      publish_stop();
      return;
    }
    // Interpolate between the straight-ahead pulse and the measured pulse for this side.
    const double curvature_limit_per_m =
      curvature_per_m >= 0.0 ? left_curvature_ : right_curvature_;
    const double pulse_limit_us = curvature_per_m >= 0.0 ? left_us_ : right_us_;
    const double pulse_us =
      center_us_ + curvature_per_m / curvature_limit_per_m * (pulse_limit_us - center_us_);
    const double duty = physical_duty_ * (speed_mps / physical_speed_mps_);
    if (duty + 1.0e-9 < physical_min_duty_) {
      publish_stop();
      return;
    }
    last_command_time_ = std::chrono::steady_clock::now();
    have_received_command_ = true;
    command_timed_out_ = false;
    publish_actuators(std::max(duty, physical_min_duty_), pulse_us);
  }

  void accept_command(const geometry_msgs::msg::Twist & input)
  {
    last_command_time_ = std::chrono::steady_clock::now();
    have_received_command_ = true;
    command_timed_out_ = false;

    geometry_msgs::msg::Twist output;
    output.linear.x = input.linear.x;

    const double speed_mps = input.linear.x;
    if (std::abs(speed_mps) > 1.0e-3) {
      // AckermannDrive applies the direction sign internally, so divide by
      // absolute speed to preserve the usual yaw-rate convention in reverse.
      output.angular.z = std::atan(
        wheelbase_m_ * input.angular.z / std::abs(speed_mps));
    }

    command_publisher_->publish(output);
  }

  double wheelbase_m_{0.155};
  double command_timeout_s_{0.5};
  bool require_behavior_owner_{false};
  bool physical_output_{false};
  bool multi_goal_search_{false};
  bool physical_stopped_{false};
  double physical_speed_mps_{0.0};
  double physical_duty_{0.0};
  double physical_min_duty_{0.0};
  double left_curvature_{0.0};
  double right_curvature_{0.0};
  double left_us_{0.0};
  double center_us_{0.0};
  double right_us_{0.0};
  bool have_received_owner_{false};
  std::string command_owner_{"stop"};
  std::chrono::steady_clock::time_point last_command_time_{
    std::chrono::steady_clock::now()};
  bool have_received_command_{false};
  bool command_timed_out_{false};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr actuator_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr follow_command_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_owner_subscription_;
  rclcpp::TimerBase::SharedPtr timeout_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AckermannTwistAdapter>());
  rclcpp::shutdown();
  return 0;
}
