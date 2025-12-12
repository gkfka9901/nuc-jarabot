//
// Created by cobot on 25. 7. 18.
//

#define SERIAL_PORT_TAG "serial_port"
#define FRONT_DIRECTION 0
#define BACK_DIRECTION 1
#define VELOCITY_SCALE_M_TO_MM 1000

#include "controller/motor_controller.hpp"

#include <fmt/format.h>
#include <nav2_util/node_utils.hpp>

#include "controller/motor_data.hpp"
#include "controller/utils.hpp"

namespace wm_robotics::motor_controller
{
  MotorController::MotorController(const rclcpp::NodeOptions &options) : LifecycleNode("motor_controller", "", options)
  {
    nav2_util::declare_parameter_if_not_declared(this, "auto_start", rclcpp::ParameterValue(true));
    get_parameter("auto_start", is_auto_start_);
  }

  MotorController::~MotorController() { port_.close(); }

  nav2_util::CallbackReturn MotorController::on_configure(const rclcpp_lifecycle::State &/*previous_state*/)
  {
    std::string serial_port_tag = std::string(SERIAL_PORT_TAG);
    nav2_util::declare_parameter_if_not_declared(this, serial_port_tag + ".port_name",
                                                 rclcpp::ParameterValue("/dev/ttyUSB0"));
    nav2_util::declare_parameter_if_not_declared(this, serial_port_tag + ".baud_rate", rclcpp::ParameterValue(38400));
    nav2_util::declare_parameter_if_not_declared(this, serial_port_tag + ".char_size", rclcpp::ParameterValue(8));
    nav2_util::declare_parameter_if_not_declared(this, serial_port_tag + ".stop_bits", rclcpp::ParameterValue(1));
    nav2_util::declare_parameter_if_not_declared(this, serial_port_tag + ".parity", rclcpp::ParameterValue("none"));
    nav2_util::declare_parameter_if_not_declared(this, serial_port_tag + ".flow_control",
                                                 rclcpp::ParameterValue("none"));
    nav2_util::declare_parameter_if_not_declared(this, "track_width", rclcpp::ParameterValue(0.45));
    nav2_util::declare_parameter_if_not_declared(this, "wheel_radius", rclcpp::ParameterValue(0.05));
    nav2_util::declare_parameter_if_not_declared(this, "max_linear_velocity", rclcpp::ParameterValue(0.5));
    nav2_util::declare_parameter_if_not_declared(this, "max_angular_velocity", rclcpp::ParameterValue(1.0));

    SerialPortOptions options;
    this->get_parameter(serial_port_tag + ".port_name", options.port_name);
    this->get_parameter(serial_port_tag + ".baud_rate", options.baud_rate);
    this->get_parameter(serial_port_tag + ".char_size", options.char_size);
    this->get_parameter(serial_port_tag + ".stop_bits", options.stop_bits);
    this->get_parameter(serial_port_tag + ".parity", options.parity);
    this->get_parameter(serial_port_tag + ".flow_control", options.flow_control);
    this->get_parameter("track_width", wheel_params_.track_width_);
    this->get_parameter("wheel_radius", wheel_params_.wheel_radius_);
    this->get_parameter("max_linear_velocity", wheel_params_.max_linear_velocity_);
    this->get_parameter("max_angular_velocity", wheel_params_.max_angular_velocity_);

    RCLCPP_INFO(this->get_logger(),
                "\n\tSerial Port Configuration:\n"
                "\t\tport_name: %s\n"
                "\t\tbaud_rate: %d\n"
                "\t\tchar_size: %d\n"
                "\t\tstop_bits: %d\n"
                "\t\tparity: %s\n"
                "\t\tflow_control: %s\n"
                "\tWheel Parameters:\n"
                "\t\ttrack_width: %.4f\n"
                "\t\twheel_radius: %.4f\n"
                "\tVelocity Limits:\n"
                "\t\tmax_linear_velocity: %.4f\n"
                "\t\tmax_angular_velocity: %.4f",
                options.port_name.c_str(), options.baud_rate, options.char_size, options.stop_bits,
                options.parity.c_str(), options.flow_control.c_str(), wheel_params_.track_width_,
                wheel_params_.wheel_radius_, wheel_params_.max_linear_velocity_, wheel_params_.max_angular_velocity_);

    port_.set_options(options);

    steady_clock_ = rclcpp::Clock(RCL_STEADY_TIME);
    callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = callback_group_;

    odom_pub_ = std::make_shared<OdometryPublisher>(this->shared_from_this());
    odom_pub_->configure();
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::SystemDefaultsQoS(),
        [this](const geometry_msgs::msg::Twist &msg) { this->cmd_vel_callback(msg); }, sub_options);
    timer_ = this->create_wall_timer(std::chrono::milliseconds(200), [this]() { control_motor(); }, callback_group_);

    return nav2_util::CallbackReturn::SUCCESS;
  }

  nav2_util::CallbackReturn MotorController::on_activate(const rclcpp_lifecycle::State &/*previous_state*/)
  {
    odom_pub_->activate();
    port_.open();
    return nav2_util::CallbackReturn::SUCCESS;
  }

  nav2_util::CallbackReturn MotorController::on_deactivate(const rclcpp_lifecycle::State &/*previous_state*/)
  {
    odom_pub_->deactivate();
    port_.close();
    return nav2_util::CallbackReturn::SUCCESS;
  }

  nav2_util::CallbackReturn MotorController::on_cleanup(const rclcpp_lifecycle::State &/*previous_state*/)
  {
    odom_pub_->cleanup();
    port_.close();
    timer_.reset();
    return nav2_util::CallbackReturn::SUCCESS;
  }

  bool MotorController::is_auto_start() { return is_auto_start_; }

  MotorControl MotorController::cmd_vel_to_motor_control_data(const geometry_msgs::msg::Twist &cmd_vel)
  {
    double linear = cmd_vel.linear.x;
    double angular = cmd_vel.angular.z;

    double vl_ms = linear - (angular * wheel_params_.track_width_ / 2.0);
    double vr_ms = linear + (angular * wheel_params_.track_width_ / 2.0);

    double speed_l_mms = compensate_wheel_velocity(vl_ms);
    double speed_r_mms = compensate_wheel_velocity(vr_ms);

    MotorControl motor_data{};
    motor_data.left_dir = (vl_ms >= 0) ? FRONT_DIRECTION : BACK_DIRECTION;
    motor_data.right_dir = (vr_ms >= 0) ? FRONT_DIRECTION : BACK_DIRECTION;
    motor_data.left_speed = static_cast<int>(std::clamp(speed_l_mms, 0.0, 1500.0));
    motor_data.right_speed = static_cast<int>(std::clamp(speed_r_mms, 0.0, 1500.0));

    return motor_data;
  }

  int MotorController::compensate_wheel_velocity(double velocity_ms)
  {
    int result_velocity_mms = 0;
    double abs_velocity_ms = std::abs(velocity_ms);

    for (const auto &segment : speed_map)
    {
      if (abs_velocity_ms > segment.lower_bound && abs_velocity_ms <= segment.upper_bound)
      {
        double delta = abs_velocity_ms - segment.lower_bound;
        result_velocity_mms = segment.base_speed + static_cast<int>(segment.slope * (VEL_COEFFICIENT * delta));
        break;
      }
    }

    return result_velocity_mms;
  }

  void MotorController::cmd_vel_callback(const geometry_msgs::msg::Twist &msg)
  {
    double max_linear = wheel_params_.max_linear_velocity_;
    double max_angular = wheel_params_.max_angular_velocity_;

    geometry_msgs::msg::TwistStamped cmd_vel;
    cmd_vel.header.stamp = steady_clock_.now();
    cmd_vel.twist.linear.x = std::clamp(msg.linear.x, -max_linear, max_linear);
    cmd_vel.twist.angular.z = std::clamp(msg.angular.z, -max_angular, max_angular);
    this->cmd_vel_ = cmd_vel;
  }

  void MotorController::control_motor()
  {
    try
    {
      // read encoder data
      EncoderCount encoder_data{};
      if (port_.read_encoder_data(encoder_data))
      {
        odom_pub_->update(encoder_data);
      }
      else
      {
        odom_pub_->update();
      }
      odom_pub_->publish_odometry();
      usleep(1000);

      // send motor control data
      double linear_vel = odom_pub_->get_current_velocity().linear.x;
      double angular_vel = odom_pub_->get_current_velocity().angular.z;

      rclcpp::Time now = steady_clock_.now();
      rclcpp::Time cmd_time(cmd_vel_.header.stamp, RCL_STEADY_TIME);
      rclcpp::Duration duration = now - cmd_time;

      MotorControl ctrl{};
      if (duration < rclcpp::Duration::from_seconds(1))
      {
        ctrl = cmd_vel_to_motor_control_data(cmd_vel_.twist);
        port_.send_motor_control_data(ctrl);
      }
      else if (linear_vel != 0.0 || angular_vel != 0.0)
      {
        ctrl.left_speed = 0;
        ctrl.right_speed = 0;
        port_.send_motor_control_data(ctrl);
      }
    }
    catch (std::exception &e)
    {
      RCLCPP_ERROR(this->get_logger(), "Exception occured: %s", e.what());
      RCLCPP_INFO(this->get_logger(), "Try to reopen serial port...");
      port_.reopen();
    }
  }

} // namespace wm_robotics::motor_controller
