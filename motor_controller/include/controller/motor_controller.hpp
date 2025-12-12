//
// Created by cobot on 25. 7. 18.
//

#ifndef CONTROLLER_HPP
#define CONTROLLER_HPP

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "controller/serial_port.hpp"
#include "controller/motor_data.hpp"
#include "controller/odometry_publisher.hpp"

namespace wm_robotics::motor_controller
{
  struct WheelParameters
  {
    double track_width_;
    double wheel_radius_;
    double max_linear_velocity_;
    double max_angular_velocity_;
  };

  class MotorController : public nav2_util::LifecycleNode
  {
  public:
    explicit MotorController(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~MotorController() override;

    CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;
    CallbackReturn on_cleanup(const rclcpp_lifecycle::State &previous_state) override;

    bool is_auto_start();

  private:
    int compensate_wheel_velocity(double velocity_ms);
    MotorControl cmd_vel_to_motor_control_data(const geometry_msgs::msg::Twist &cmd_vel);

    // callbacks
    void cmd_vel_callback(const geometry_msgs::msg::Twist &msg);
    void control_motor();

    SerialPort port_;
    std::shared_ptr<OdometryPublisher> odom_pub_;
    WheelParameters wheel_params_;

    rclcpp::Clock steady_clock_;
    rclcpp::CallbackGroup::SharedPtr callback_group_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    geometry_msgs::msg::TwistStamped cmd_vel_;
    bool is_auto_start_;
  };
} // namespace wm_robotics::motor_controller

#endif // CONTROLLER_HPP
