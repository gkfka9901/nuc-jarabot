//
// Created by cobot on 25. 7. 18.
//

#define ODOMETRY_TAG "odometry"
#define COUNTS_PER_RESOLUTION 20

#include "controller/odometry_publisher.hpp"

#include <nav2_util/node_utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
// #include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/convert.hpp>

namespace wm_robotics::motor_controller
{
  OdometryPublisher::OdometryPublisher(const nav2_util::LifecycleNode::SharedPtr &node) : node_(node)
  {
    steady_clock_ = rclcpp::Clock(RCL_STEADY_TIME);
  }

  void OdometryPublisher::configure()
  {
    std::string odom_tag = std::string(ODOMETRY_TAG);

    nav2_util::declare_parameter_if_not_declared(node_, odom_tag + ".frame_id", rclcpp::ParameterValue("odom"));
    nav2_util::declare_parameter_if_not_declared(node_, odom_tag + ".child_frame_id",
                                                 rclcpp::ParameterValue("base_link"));
    nav2_util::declare_parameter_if_not_declared(node_, odom_tag + ".meter_per_count", rclcpp::ParameterValue(0.0157));
    nav2_util::declare_parameter_if_not_declared(node_, odom_tag + ".publish_tf", rclcpp::ParameterValue(false));
    nav2_util::declare_parameter_if_not_declared(node_, "track_width", rclcpp::ParameterValue(0.45));

    node_->get_parameter(odom_tag + ".frame_id", frame_id_);
    node_->get_parameter(odom_tag + ".child_frame_id", child_frame_id_);
    node_->get_parameter(odom_tag + ".publish_tf", publish_tf_);
    node_->get_parameter(odom_tag + ".meter_per_count", meter_per_count_);
    node_->get_parameter("track_width", track_width_);

    RCLCPP_INFO(node_->get_logger(),
                "\n\tMotorController Parameters \n"
                "\tOdometry: \n"
                "\t\tframe_id: %s \n"
                "\t\tchild_frame_id: %s \n"
                "\t\ttrack_width: %.3f \n"
                "\t\tmeter_per_count: %.6f \n"
                "\t\tpublish_tf: %s",
                frame_id_.c_str(), child_frame_id_.c_str(), track_width_, meter_per_count_,
                publish_tf_ ? "true" : "false");

    odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom_wheel", 10);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(node_);
  }

  void OdometryPublisher::activate() { odom_pub_->on_activate(); }

  void OdometryPublisher::deactivate() { odom_pub_->on_deactivate(); }

  void OdometryPublisher::cleanup()
  {
    odom_pub_.reset();
    tf_broadcaster_.reset();
  }

  void OdometryPublisher::update(const EncoderCount &counts)
  {
    if (pre_time_.has_value() && pre_counts_.has_value())
    {
      int dl = compute_delta(counts.left_counts, pre_counts_.value().left_counts);
      int dr = compute_delta(counts.right_counts, pre_counts_.value().right_counts);

      double d_left = dl * meter_per_count_;
      double d_right = dr * meter_per_count_;
      double d_center = (d_left + d_right) * 0.5;
      double d_theta = (d_right - d_left) / track_width_;

      double heading = robot_pose_.theta + d_theta * 0.5;
      robot_pose_.x += d_center * cos(heading);
      robot_pose_.y += d_center * sin(heading);
      robot_pose_.theta = normalize_angle(robot_pose_.theta + d_theta);

      double dt = (steady_clock_.now() - pre_time_.value()).seconds();

      double raw_linear = d_center / dt;
      double raw_angular = d_theta / dt;

      robot_velocity_.linear.x = raw_linear;
      robot_velocity_.angular.x = raw_angular;
    }
    else
    {
      RCLCPP_INFO(node_->get_logger(), "Not yet encoder receive");
    }

    pre_counts_ = counts;
    pre_time_ = steady_clock_.now();
  }

  void OdometryPublisher::update()
  {
    if (pre_counts_.has_value())
    {
      this->update(pre_counts_.value());
    }
  }

  void OdometryPublisher::publish_odometry()
  {
    tf2::Quaternion q;
    q.setRPY(0, 0, robot_pose_.theta);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = node_->now();
    odom.header.frame_id = frame_id_;
    odom.child_frame_id = child_frame_id_;
    odom.pose.pose.position.x = robot_pose_.x;
    odom.pose.pose.position.y = robot_pose_.y;
    odom.pose.pose.orientation = tf2::toMsg(q);
    odom.twist.twist = robot_velocity_;

    odom_pub_->publish(odom);

    if (publish_tf_)
    {
      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp = node_->now();
      tf_msg.header.frame_id = frame_id_;
      tf_msg.child_frame_id = child_frame_id_;
      tf_msg.transform.translation.x = robot_pose_.x;
      tf_msg.transform.translation.y = robot_pose_.y;
      tf_msg.transform.rotation = tf2::toMsg(q);

      tf_broadcaster_->sendTransform(tf_msg);
    }
  }

  geometry_msgs::msg::Twist OdometryPublisher::get_current_velocity() const { return robot_velocity_; }

  int OdometryPublisher::compute_delta(int current, int previous)
  {
    constexpr int ENCODER_MAX = 10000;

    int delta = current - previous;
    if (delta > ENCODER_MAX / 2)
      delta -= ENCODER_MAX;
    else if (delta < -ENCODER_MAX / 2)
      delta += ENCODER_MAX;
    return delta;
  }

  double OdometryPublisher::normalize_angle(double angle)
  {
    const double result = fmod(angle + M_PI, 2.0 * M_PI);
    if (result <= 0.0)
      return result + M_PI;
    return result - M_PI;
  }

} // namespace wm_robotics::motor_controller
