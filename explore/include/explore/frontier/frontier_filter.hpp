//
// Created by wavem on 25. 3. 18.
//

#pragma once

#include <explore/frontier/frontier_search.hpp>
#include <geometry_msgs/msg/detail/pose_stamped__struct.hpp>

namespace explore {
    class FrontierFilter {
    public:
        explicit FrontierFilter(double costmap_resolution = 0.05);

        ~FrontierFilter() = default;

        void update_aborted_list(const std::vector<Frontier> &frontiers);

        void sort_aborted_list_by_distance(const geometry_msgs::msg::Pose &robot_pose);

        void register_succeeded_goal(const geometry_msgs::msg::Point &goal);
        void register_failed_goal(const geometry_msgs::msg::Point &goal);

        bool is_aborted(const geometry_msgs::msg::Point &goal) const;

        bool is_black_listed(const geometry_msgs::msg::Point &goal) const;

        std::vector<Frontier> get_filtered_frontiers(const std::vector<Frontier> &frontiers) const;

        void set_costmap_resolution(double costmap_resolution);

        const std::vector<geometry_msgs::msg::Point> &get_aborted_list() const { return aborted_list_; }
        const std::vector<geometry_msgs::msg::Point> &get_black_list() const { return black_list_; }

        size_t get_aborted_list_size() const { return aborted_list_.size(); }
        size_t get_black_list_size() const { return black_list_.size(); }

        bool is_aborted_list_empty() const { return aborted_list_.empty(); }
        bool is_black_list_empty() const { return black_list_.empty(); }

        bool is_same_point(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b) const;

    private:
        void add_aborted(const geometry_msgs::msg::Point &goal);
        void add_black_listed(const geometry_msgs::msg::Point &goal);

        std::vector<geometry_msgs::msg::Point> aborted_list_;
        std::vector<geometry_msgs::msg::Point> black_list_;
        double costmap_resolution_;
    };
} // explore
