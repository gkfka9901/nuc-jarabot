//
// Created by wavem on 25. 5. 1.
//

#include "explore/visualization/visualizer.hpp"

#include <utility>
#include "explore/visualization/colors.hpp"

namespace explore {
    Visualizer::Visualizer(
        const rclcpp::Node::SharedPtr &node,
        const std::shared_ptr<FrontierFilter> &frontier_filter
    ) : node_(node), frontier_filter_(frontier_filter) {
        frontier_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>("frontiers", rclcpp::SystemDefaultsQoS());
        frontier_cells_pub_ = node_->create_publisher<nav_msgs::msg::GridCells>("frontier_cells", rclcpp::SystemDefaultsQoS());
        plan_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>("explore_plan", rclcpp::SystemDefaultsQoS());
    }

    visualization_msgs::msg::Marker Visualizer::create_sphere_marker(int id, const rclcpp::Time &stamp, std::string ns, int lifetime, double scale) {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = global_frame_id_;
        marker.header.stamp = stamp;

        marker.ns = std::move(ns);
        marker.id = id;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.type = visualization_msgs::msg::Marker::SPHERE;
        marker.lifetime = rclcpp::Duration::from_seconds(lifetime);

        marker.scale.x = scale;
        marker.scale.y = scale;
        marker.scale.z = scale;

        return marker;
    }

    visualization_msgs::msg::Marker Visualizer::create_line_marker(int id, const rclcpp::Time &stamp, std::string ns, int lifetime, double scale) {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = global_frame_id_;
        marker.header.stamp = stamp;

        marker.ns = std::move(ns);
        marker.id = id;
        marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.lifetime = rclcpp::Duration::from_seconds(lifetime);

        marker.color.r = 1.0;
        marker.color.g = 1.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;

        marker.pose.orientation.w = 1.0;
        marker.scale.x = scale;

        return marker;
    }

    void Visualizer::visualize_frontiers(const std::vector<Frontier> &frontiers, geometry_msgs::msg::Point current_goal) {
        visualization_msgs::msg::MarkerArray markers_msg;
        int id = 0;
        std::string ns = "frontiers";
        rclcpp::Time now = node_->now();

        // frontier centroids
        for (const auto &frontier: frontiers) {
            if (frontier_filter_->is_black_listed(frontier.centroid) || frontier_filter_->is_aborted(frontier.centroid)) {
                continue;
            }

            visualization_msgs::msg::Marker marker = create_sphere_marker(id, now, ns, 0, 0.1);
            marker.pose.position = frontier.centroid;
            marker.color = GRAY;

            markers_msg.markers.push_back(marker);
            id++;
        }

        // blacklist
        for (const auto &point: frontier_filter_->get_black_list()) {
            visualization_msgs::msg::Marker marker = create_sphere_marker(id, now, ns, 0, 0.2);
            marker.pose.position = point;
            marker.color = RED;

            markers_msg.markers.push_back(marker);
            id++;
        }

        // aborted list
        for (const auto &point: frontier_filter_->get_aborted_list()) {
            visualization_msgs::msg::Marker marker = create_sphere_marker(id, now, ns, 0, 0.2);
            marker.pose.position = point;
            marker.color = YELLOW;

            markers_msg.markers.push_back(marker);
            id++;
        }

        // current goal
        visualization_msgs::msg::Marker cur_goal_marker = create_sphere_marker(id, now, ns, 0, 0.3);
        cur_goal_marker.pose.position = current_goal;
        cur_goal_marker.color = GREEN;
        markers_msg.markers.push_back(cur_goal_marker);
        id++;

        // delete previous markers, which are now unused
        int current_markers_count = static_cast<int>(markers_msg.markers.size());
        for (; id < last_frontier_count_; id++) {
            visualization_msgs::msg::Marker del_marker = create_sphere_marker(id, now, ns, 0, 0.0);
            del_marker.action = visualization_msgs::msg::Marker::DELETE;
            del_marker.id = int(id);
            markers_msg.markers.push_back(del_marker);
        }

        last_frontier_count_ = current_markers_count;
        frontier_pub_->publish(markers_msg);
    }

    void Visualizer::visualize_frontier_cells(const std::vector<Frontier> &frontiers) {
        nav_msgs::msg::GridCells grid_cells;
        grid_cells.header.frame_id = global_frame_id_;
        grid_cells.header.stamp = node_->now();

        grid_cells.cell_width = 0.05;
        grid_cells.cell_height = 0.05;

        for (const auto &frontier: frontiers) {
            for (const auto &point: frontier.points) {
                grid_cells.cells.push_back(point);
            }
        }

        frontier_cells_pub_->publish(grid_cells);
    }

    void Visualizer::visualize_plans(const std::vector<nav_msgs::msg::Path> &plans) {
        visualization_msgs::msg::MarkerArray marker_array;
        int id = 0;
        std::string ns = "explore_plan";
        rclcpp::Time now = node_->now();

        for (const auto &plan: plans) {
            visualization_msgs::msg::Marker marker = create_line_marker(id, now, ns, 0, 0.05);
            for (const auto &pose_stamped: plan.poses) {
                geometry_msgs::msg::Point p;
                p.x = pose_stamped.pose.position.x;
                p.y = pose_stamped.pose.position.y;
                p.z = pose_stamped.pose.position.z;
                marker.points.push_back(p);
            }

            marker_array.markers.push_back(marker);
            id++;
        }

        // delete previous markers, which are now unused
        int current_markers_count = static_cast<int>(marker_array.markers.size());
        for (; id < last_plan_count_; id++) {
            visualization_msgs::msg::Marker marker = create_line_marker(id, now, ns, 0, 0.05);
            marker.action = visualization_msgs::msg::Marker::DELETE;

            marker_array.markers.push_back(marker);
        }

        last_plan_count_ = current_markers_count;
        plan_pub_->publish(marker_array);
    }
} // explore::visualization
