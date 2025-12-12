//
// Created by wavem on 25. 2. 25.
//

#pragma once

#include "explore/lifecycle_node_checker.hpp"
#include "explore/warm_up_client.hpp"
#include "explore/frontier/frontier_search.hpp"
#include "explore/frontier/frontier_filter.hpp"
#include "explore/costmap/costmap_client.hpp"
#include "explore/planner/theta_star_planner.hpp"
#include "explore/visualization/visualizer.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "nav2_util/lifecycle_node.hpp"

#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

#include <string>
#include <vector>
#include <cmath>
#include <memory>

#define ACTION_NAME "navigate_to_pose"

namespace explore {
    enum class ExplorationState {
        IDLE,
        WARMING_UP,
        SEND_GOAL,
        MOVING_TO_GOAL,
        GOAL_REACHED,
        FAILED_TO_REACH,
        COMPLETE
    };

    static const std::map<ExplorationState, std::string> ExplorationStateStr = {
        std::pair<ExplorationState, std::string>(ExplorationState::IDLE, "IDLE"),
        std::pair<ExplorationState, std::string>(ExplorationState::WARMING_UP, "WARMING_UP"),
        std::pair<ExplorationState, std::string>(ExplorationState::SEND_GOAL, "SEND_GOAL"),
        std::pair<ExplorationState, std::string>(ExplorationState::MOVING_TO_GOAL, "MOVING_TO_GOAL"),
        std::pair<ExplorationState, std::string>(ExplorationState::GOAL_REACHED, "GOAL_REACHED"),
        std::pair<ExplorationState, std::string>(ExplorationState::FAILED_TO_REACH, "FAILED_TO_REACH"),
        std::pair<ExplorationState, std::string>(ExplorationState::COMPLETE, "COMPLETE")
    };

    class Explore : public rclcpp::Node {
    public:
        Explore();

        ~Explore();

        void init();

        using NavAction = nav2_msgs::action::NavigateToPose;
        using NavGoalHandle = rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>;
        using NavCancelResponse = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::CancelResponse;

    private:
        void make_plan();

        std::vector<geometry_msgs::msg::PoseStamped> create_goal_candidates(
            const std::vector<Frontier> &frontiers,
            const geometry_msgs::msg::Pose &robot_pose
        );

        std::optional<geometry_msgs::msg::PoseStamped> find_nearest_goal(
            const std::vector<geometry_msgs::msg::PoseStamped> &goal_candidates,
            const geometry_msgs::msg::Pose &robot_pose
        );

        void send_goal_to_nav_server(const geometry_msgs::msg::Pose &goal);

        void handle_nav_feedback(const std::shared_ptr<const NavAction::Feedback> feedback);

        void handle_nav_result(const NavGoalHandle::WrappedResult &result, const geometry_msgs::msg::Point &frontier_goal);

        void update_exploration_state(const ExplorationState &state);

        void publish_explore_state(const ExplorationState &state);

        bool is_ready();

        bool is_frontier(const std::vector<Frontier> &frontiers, geometry_msgs::msg::Point goal);

        // publishers & subscribers
        rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr explore_state_publisher_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr frontier_marker_publisher_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr explore_plan_publisher_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr cmd_explore_subscription_;
        rclcpp::CallbackGroup::SharedPtr cbg_cmd_explore_subscription_;

        // action client
        rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav_to_pose_client_;
        std::optional<NavGoalHandle::SharedPtr> nav_goal_handle_;

        // tf2_ros objects
        tf2_ros::Buffer tf_buffer_;
        tf2_ros::TransformListener tf_listener_;

        // explore objects
        std::shared_ptr<FrontierSearch> frontier_search_;
        std::shared_ptr<FrontierFilter> frontier_filter_;
        std::shared_ptr<ThetaStarPlanner> planner_;
        std::shared_ptr<Costmap2DClient> costmap_client_;
        rclcpp::TimerBase::SharedPtr exploring_timer_;
        rclcpp::CallbackGroup::SharedPtr cbg_exploring_timer_;
        rclcpp::Clock steady_clock_;

        // for warming up objects
        std::shared_ptr<WarmUpClient> warm_up_client_;
        std::shared_ptr<LifecycleNodeChecker> node_checker_;
        std::optional<std::shared_ptr<Visualizer>> visualizer_;

        // cache datas
        ExplorationState state_;
        geometry_msgs::msg::Point current_goal_;
        rclcpp::Time last_progress_;
        double prev_distance_remaining_;
        int empty_frontier_count_;
        bool is_running_ = false;

        std::string bt_file_path_;

        // parameters
        double planner_frequency_;
        double min_frontier_size_;
        int max_planning_size_;
        double potential_scale_, gain_scale_;
        double progress_timeout_;
        bool visualize_;
        int how_many_corners_;
        double w_euc_cost_;
        double w_traversal_cost_;
    };
} // explore
