//
// Created by cobot on 25. 7. 18.
//

#ifndef ODOMETRY_PUBLISHER_HPP
#define ODOMETRY_PUBLISHER_HPP

#include <rclcpp/rclcpp.hpp>

#include <nav2_util/lifecycle_node.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "controller/motor_data.hpp"

namespace wm_robotics::motor_controller
{
  struct RobotPose2D
  {
    double x;
    double y;
    double theta;
  };

  class OdometryPublisher
  {
  public:
    explicit OdometryPublisher(const nav2_util::LifecycleNode::SharedPtr &node);
    ~OdometryPublisher() = default;

    void update(const EncoderCount &counts);
    void update();
    void publish_odometry();

    geometry_msgs::msg::Twist get_current_velocity() const;

    void configure();
    void activate();
    void deactivate();
    void cleanup();

  private:
    int compute_delta(int current, int previous);
    double normalize_angle(double angle);

    nav2_util::LifecycleNode::SharedPtr node_;
    rclcpp::Clock steady_clock_;

    rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    std::optional<EncoderCount> pre_counts_;
    std::optional<rclcpp::Time> pre_time_;

    RobotPose2D robot_pose_{};
    geometry_msgs::msg::Twist robot_velocity_{};

    std::string frame_id_, child_frame_id_;
    double track_width_, meter_per_count_;
    bool publish_tf_;
  };

} // namespace wm_robotics::motor_controller

#endif // ODOMETRY_PUBLISHER_HPP
