//
// Created by wavem on 25. 3. 18.
//

#include "explore/frontier/frontier_search.hpp"
#include "explore/frontier/frontier_filter.hpp"

namespace explore {
    FrontierFilter::FrontierFilter(double costmap_resolution) : costmap_resolution_(costmap_resolution) {
    }

    void FrontierFilter::update_aborted_list(const std::vector<Frontier> &frontiers) {
        std::vector<geometry_msgs::msg::Point> updated;
        for (const auto &frontier: frontiers) {
            if (is_aborted(frontier.centroid) && !is_black_listed(frontier.centroid)) {
                updated.push_back(frontier.centroid);
            }
        }
        aborted_list_ = std::move(updated);
    }

    void FrontierFilter::sort_aborted_list_by_distance(const geometry_msgs::msg::Pose &robot_pose) {
        std::sort(aborted_list_.begin(), aborted_list_.end(),
                  [&](const auto &a, const auto &b) {
                      double da = std::hypot(a.x - robot_pose.position.x, a.y - robot_pose.position.y);
                      double db = std::hypot(b.x - robot_pose.position.x, b.y - robot_pose.position.y);
                      return da < db;
                  });
    }

    void FrontierFilter::add_aborted(const geometry_msgs::msg::Point &goal) {
        if (!is_aborted(goal)) {
            aborted_list_.push_back(goal);
        }
    }

    void FrontierFilter::add_black_listed(const geometry_msgs::msg::Point &goal) {
        aborted_list_.erase(
            std::remove_if(aborted_list_.begin(), aborted_list_.end(),
                           [&](const auto &pt) { return is_same_point(pt, goal); }),
            aborted_list_.end()
        );

        if (!is_black_listed(goal)) {
            black_list_.push_back(goal);
        }
    }

    void FrontierFilter::register_succeeded_goal(const geometry_msgs::msg::Point &goal) {
        add_black_listed(goal);
    }

    void FrontierFilter::register_failed_goal(const geometry_msgs::msg::Point &goal) {
        if (is_aborted(goal)) {
            add_black_listed(goal);
        } else {
            add_aborted(goal);
        }
    }

    bool FrontierFilter::is_aborted(const geometry_msgs::msg::Point &goal) const {
        return std::any_of(aborted_list_.begin(), aborted_list_.end(),
                           [&](const auto &pt) { return is_same_point(pt, goal); });
    }

    bool FrontierFilter::is_black_listed(const geometry_msgs::msg::Point &goal) const {
        return std::any_of(black_list_.begin(), black_list_.end(),
                           [&](const auto &pt) { return is_same_point(pt, goal); });
    }

    std::vector<Frontier> FrontierFilter::get_filtered_frontiers(const std::vector<Frontier> &frontiers) const {
        std::vector<Frontier> result;
        for (const auto &frontier : frontiers) {
            if (!is_aborted(frontier.centroid) && !is_black_listed(frontier.centroid)) {
                result.push_back(frontier);
            }
        }
        return result;
    }

    bool FrontierFilter::is_same_point(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b) const {
        constexpr double tolerance_factor = 5.0;
        double dx = std::fabs(a.x - b.x);
        double dy = std::fabs(a.y - b.y);
        return dx < tolerance_factor * costmap_resolution_ &&
               dy < tolerance_factor * costmap_resolution_;
    }

    void FrontierFilter::set_costmap_resolution(double costmap_resolution) {
        costmap_resolution_ = costmap_resolution;
    }
} // explore
