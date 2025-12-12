//
// Created by wavem on 25. 5. 1.
//

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/grid_cells.hpp>
#include <utility>
#include <visualization_msgs/msg/marker_array.hpp>

#include "explore/frontier/frontier_filter.hpp"

namespace explore {
    class Visualizer {
    public:
        Visualizer(const rclcpp::Node::SharedPtr &node, const std::shared_ptr<FrontierFilter> &frontier_filter);
        ~Visualizer() = default;

        void visualize_frontiers(const std::vector<Frontier> &frontiers, geometry_msgs::msg::Point current_goal);
        void visualize_plans(const std::vector<nav_msgs::msg::Path> &plans);
        void visualize_frontier_cells(const std::vector<Frontier> &frontiers);

        void set_global_frame_id(const std::string &global_frame_id) { global_frame_id_ = global_frame_id; }

    private:
        visualization_msgs::msg::Marker create_sphere_marker(int id, const rclcpp::Time &stamp, std::string ns, int lifetime, double scale);
        visualization_msgs::msg::Marker create_line_marker(int id, const rclcpp::Time &stamp, std::string ns, int lifetime, double scale);

        rclcpp::Node::SharedPtr node_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr frontier_pub_;
        rclcpp::Publisher<nav_msgs::msg::GridCells>::SharedPtr frontier_cells_pub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr plan_pub_;
        std::shared_ptr<FrontierFilter> frontier_filter_;

        std::string global_frame_id_;

        int last_frontier_count_;
        int last_plan_count_;
    };
} //explore
