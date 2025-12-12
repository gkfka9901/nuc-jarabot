//
// Created by wavem on 25. 2. 25.
//

#include "explore/explore.hpp"
#include "explore/logger.hpp"

#include <algorithm>

namespace explore {
    Explore::Explore() : rclcpp::Node("explore_node"), tf_buffer_(this->get_clock()),
                         tf_listener_(tf_buffer_), steady_clock_(rclcpp::Clock(RCL_STEADY_TIME)),
                         state_(ExplorationState::IDLE), prev_distance_remaining_(std::numeric_limits<double>::max()) {
        RCL_LOG_INFO(get_logger(), "explore node launched!");

        this->declare_parameter<float>("planner_frequency", 1.0);
        this->declare_parameter<float>("progress_timeout", 15.0);
        this->declare_parameter<bool>("visualize", false);
        this->declare_parameter<float>("potential_scale", 1.0);
        this->declare_parameter<float>("gain_scale", 0.0);
        this->declare_parameter<float>("min_frontier_size", 0.1);
        this->declare_parameter<int>("max_planning_size", 5);
        this->declare_parameter<int>("how_many_corners", 8);
        this->declare_parameter<double>("w_euc_cost", 1.0);
        this->declare_parameter<double>("w_traversal_cost", 2.0);

        this->get_parameter("planner_frequency", planner_frequency_);
        this->get_parameter("progress_timeout", progress_timeout_);
        this->get_parameter("visualize", visualize_);
        this->get_parameter("potential_scale", potential_scale_);
        this->get_parameter("gain_scale", gain_scale_);
        this->get_parameter("min_frontier_size", min_frontier_size_);
        this->get_parameter("max_planning_size", max_planning_size_);
        this->get_parameter("how_many_corners", how_many_corners_);
        this->get_parameter("w_euc_cost", w_euc_cost_);
        this->get_parameter("w_traversal_cost", w_traversal_cost_);

        RCL_LOG_INFO(get_logger(), "planner_frequency: %f", planner_frequency_);
        RCL_LOG_INFO(get_logger(), "progress_timeout: %f", progress_timeout_);
        RCL_LOG_INFO(get_logger(), "visualize: %i", visualize_);
        RCL_LOG_INFO(get_logger(), "potential_scale: %f", potential_scale_);
        RCL_LOG_INFO(get_logger(), "gain_scale: %f", gain_scale_);
        RCL_LOG_INFO(get_logger(), "min_frontier_size: %f", min_frontier_size_);
        RCL_LOG_INFO(get_logger(), "max_planning_size: %d", max_planning_size_);
        RCL_LOG_INFO(get_logger(), "how_many_corners: %d", how_many_corners_);
        RCL_LOG_INFO(get_logger(), "w_euc_cost: %f", w_euc_cost_);
        RCL_LOG_INFO(get_logger(), "w_traversal_cost: %f", w_traversal_cost_);

        bt_file_path_ = ament_index_cpp::get_package_share_directory("explore") + "/behavior_trees/explore_recovery_and_replanning.xml";
        // bt_file_path_ = "/home/airbot/airbot_ws/install/explore/share/explore/behavior_trees/explore_recovery_and_replanning.xml";
        nav_to_pose_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(this, ACTION_NAME);

        // initialize publishers
        rclcpp::QoS qos_profile = rclcpp::QoS(1).transient_local().reliable();
        explore_state_publisher_ = this->create_publisher<std_msgs::msg::UInt8>("explore_status", qos_profile);

        // initialize subscriptions
        rclcpp::SubscriptionOptions options = rclcpp::SubscriptionOptions();
        cbg_cmd_explore_subscription_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        options.callback_group = cbg_cmd_explore_subscription_;
        cmd_explore_subscription_ = this->create_subscription<std_msgs::msg::Bool>(
            "cmd_explore", qos_profile,
            [this](const std_msgs::msg::Bool &msg) {
                RCLCPP_INFO(get_logger(), "cmd_explore received! data: %s", msg.data ? "true" : "false");
                is_running_ = msg.data;

                if (msg.data == false/* && state_ != ExplorationState::COMPLETE*/) {
                    RCLCPP_INFO(get_logger(), "pause request received. cancel current goal!");
                    nav_to_pose_client_->async_cancel_all_goals();
                    update_exploration_state(ExplorationState::FAILED_TO_REACH);
                }
            },
            options
        );
    }

    Explore::~Explore() {
    }

    void Explore::init() {
        // initialize frontier filter
        frontier_filter_ = std::make_shared<FrontierFilter>();

        if (visualize_) {
            visualizer_ = std::make_shared<Visualizer>(this->shared_from_this(), frontier_filter_);
        }

        node_checker_ = std::make_shared<LifecycleNodeChecker>(
            this->shared_from_this(),
            std::vector<std::string>{"bt_navigator", "velocity_smoother"}
        );

        costmap_client_ = std::make_shared<Costmap2DClient>(this->shared_from_this(), &tf_buffer_);
        warm_up_client_ = std::make_shared<WarmUpClient>(this->shared_from_this());

        // initialize frontier search
        frontier_search_ = std::make_shared<FrontierSearch>(
            costmap_client_->get_costmap(),
            potential_scale_,
            gain_scale_,
            min_frontier_size_
        );

        // initialize planner
        planner_ = std::make_shared<ThetaStarPlanner>(
            costmap_client_->get_costmap(),
            how_many_corners_,
            w_euc_cost_,
            w_traversal_cost_
        );

        // initialize timer
        cbg_exploring_timer_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        exploring_timer_ = create_wall_timer(
            std::chrono::milliseconds((uint16_t) (1000.0 / planner_frequency_)),
            std::bind(&Explore::make_plan, this),
            cbg_exploring_timer_
        );
    }

    void Explore::make_plan() {
        publish_explore_state(state_);

        if (state_ == ExplorationState::COMPLETE || !is_ready()) {
            return;
        }
        if (!is_running_) {
            RCL_LOG_INFO(get_logger(), "waiting for start command...");
            return;
        }

        // declare robot pose
        geometry_msgs::msg::Pose robot_pose = costmap_client_->get_tf_robot_pose();

        // search frontiers
        std::vector<Frontier> frontiers = frontier_search_->search_from(robot_pose.position);

        // remove frontier if in aborted list or black list
        frontier_filter_->update_aborted_list(frontiers);
        frontiers = frontier_filter_->get_filtered_frontiers(frontiers);

        // update warm up client's frontier data
        warm_up_client_->update_frontiers(frontiers);

        // if warm up not started, start warming up
        if (warm_up_client_->get_warming_up_state() == WarmingUpState::IDLE) {
            RCL_LOG_INFO(this->get_logger(), "start warming up!");
            warm_up_client_->start_warming_up();
            update_exploration_state(ExplorationState::WARMING_UP);
        }

        // check warming up completed
        if (warm_up_client_->get_warming_up_state() != WarmingUpState::COMPLETED) {
            RCL_LOG_INFO(this->get_logger(), "Waiting for warming up completed...");
            return;
        }

        // visualize frontiers if visualize parameter true
        if (visualizer_.has_value()) {
            visualizer_->get()->set_global_frame_id(costmap_client_->get_global_frame_id());
            visualizer_->get()->visualize_frontiers(frontiers, current_goal_);
            visualizer_->get()->visualize_frontier_cells(frontiers);
        }

        // check complete exploring
        if (frontiers.empty() && frontier_filter_->is_aborted_list_empty()) {
            if (state_ != ExplorationState::SEND_GOAL && state_ != ExplorationState::MOVING_TO_GOAL) {
                empty_frontier_count_++;
                RCL_LOG_INFO(this->get_logger(), "No frontier found: %d", empty_frontier_count_);
            }

            // if frontier empty occurred higher 10, complete exploring
            if (empty_frontier_count_ >= 10 && state_ != ExplorationState::COMPLETE) {
                update_exploration_state(ExplorationState::COMPLETE);
            }

            return;
        }

        if (state_ == ExplorationState::SEND_GOAL || state_ == ExplorationState::MOVING_TO_GOAL) {
            if (is_frontier(frontiers, current_goal_)) {
                return;
            }
            if (frontier_filter_->is_aborted(current_goal_)) {
                return;
            }
        }

        // find nearest goal
        std::vector<geometry_msgs::msg::PoseStamped> goal_candidates = create_goal_candidates(frontiers, robot_pose);
        std::optional<geometry_msgs::msg::PoseStamped> target_goal = find_nearest_goal(goal_candidates, robot_pose);

        // send goal
        if (target_goal.has_value()) {
            auto cancel_future = nav_to_pose_client_->async_cancel_all_goals();
            cancel_future.wait_for(std::chrono::milliseconds(500));

            RCL_LOG_INFO(this->get_logger(), "frontier list size: %lu", frontiers.size());
            RCL_LOG_INFO(this->get_logger(), "aborted list size: %lu", frontier_filter_->get_aborted_list_size());
            RCL_LOG_INFO(this->get_logger(), "black list size: %lu", frontier_filter_->get_black_list_size());

            current_goal_ = target_goal.value().pose.position;
            last_progress_ = steady_clock_.now();
            update_exploration_state(ExplorationState::SEND_GOAL);

            send_goal_to_nav_server(target_goal.value().pose);
        }
    }

    void Explore::update_exploration_state(const ExplorationState &state) {
        if (state_ != state && state_ != ExplorationState::COMPLETE) {
            RCL_LOG_INFO(get_logger(), "Explore State: %s", ExplorationStateStr.at(state).c_str());
            state_ = state;
        }
    }

    void Explore::publish_explore_state(const ExplorationState &state) {
        static constexpr uint8_t PREPARATION_STATE = 0;
        static constexpr uint8_t WAIT_START_COMMAND_STATE = 1;
        static constexpr uint8_t STOP_STATE = 2;
        static constexpr uint8_t EXPLORING_STATE = 3;
        static constexpr uint8_t COMPLETE_STATE = 4;
        static constexpr uint8_t ERROR_STATE = 5;

        std_msgs::msg::UInt8 state_msg;
        if (state == ExplorationState::COMPLETE) {
            state_msg.data = COMPLETE_STATE;
        } else if (state == ExplorationState::IDLE) {
            if (!is_ready()) {
                state_msg.data = node_checker_->get_inactive_duration() >= std::chrono::seconds(30) ? ERROR_STATE : PREPARATION_STATE;
            } else {
                state_msg.data = WAIT_START_COMMAND_STATE;
            }
        } else {
            if (is_running_) {
                if (!is_ready()) {
                    state_msg.data = node_checker_->get_inactive_duration() >= std::chrono::seconds(30) ? ERROR_STATE : EXPLORING_STATE;
                } else {
                    state_msg.data = EXPLORING_STATE;
                }
            } else {
                if (!is_ready()) {
                    state_msg.data = node_checker_->get_inactive_duration() >= std::chrono::seconds(30) ? ERROR_STATE : STOP_STATE;
                } else {
                    state_msg.data = STOP_STATE;
                }
            }
        }

        explore_state_publisher_->publish(state_msg);
    }

    bool Explore::is_frontier(const std::vector<Frontier> &frontiers, geometry_msgs::msg::Point goal) {
        return std::any_of(frontiers.begin(), frontiers.end(),
                           [&](const Frontier &frontier) { return frontier_filter_->is_same_point(frontier.centroid, goal); });
    }

    // should be called after Init() method called
    bool Explore::is_ready() {
        // check required nodes ready
        if (!node_checker_->is_all_nodes_available()) {
            RCL_LOG_INFO(this->get_logger(), "Waiting for all required node activated...");
            return false;
        }

        // check warm up server ready. just check when warm up not completed
        if (warm_up_client_->get_warming_up_state() != WarmingUpState::COMPLETED && !warm_up_client_->is_warm_up_server_ready()) {
            RCL_LOG_INFO(this->get_logger(), "Waiting for warm up server ready...");
            return false;
        }

        // check costmap update
        if (!costmap_client_->is_costmap_initialized()) {
            RCL_LOG_INFO(this->get_logger(), "Waiting for costmap initialized...");
            return false;
        }

        return true;
    }

    std::vector<geometry_msgs::msg::PoseStamped> Explore::create_goal_candidates(
        const std::vector<Frontier> &frontiers,
        const geometry_msgs::msg::Pose &robot_pose
    ) {
        std::vector<geometry_msgs::msg::PoseStamped> goal_candidates;

        auto create_pose_stamped = [&](const geometry_msgs::msg::Point &point) {
            geometry_msgs::msg::PoseStamped candidate;
            candidate.header.frame_id = costmap_client_->get_base_frame_id();
            candidate.header.stamp = this->now();
            candidate.pose.position = point;
            candidate.pose.orientation.w = 1.0;
            return candidate;
        };
        if (!frontiers.empty()) {
            size_t count = std::min(max_planning_size_, static_cast<int>(frontiers.size()));
            for (int i = 0; i < static_cast<int>(count); ++i) {
                goal_candidates.push_back(create_pose_stamped(frontiers[i].centroid));
            }
        } else {
            const auto &aborted = frontier_filter_->get_aborted_list();
            int count = std::min(max_planning_size_, static_cast<int>(aborted.size()));

            frontier_filter_->sort_aborted_list_by_distance(robot_pose);

            for (int i = 0; i < count; ++i) {
                goal_candidates.push_back(create_pose_stamped(aborted[i]));
            }
        }

        return goal_candidates;
    }

    std::optional<geometry_msgs::msg::PoseStamped> Explore::find_nearest_goal(
        const std::vector<geometry_msgs::msg::PoseStamped> &goal_candidates,
        const geometry_msgs::msg::Pose &robot_pose
    ) {
        std::optional<geometry_msgs::msg::PoseStamped> nearest_goal = std::nullopt;
        geometry_msgs::msg::PoseStamped robot_pose_stamped;
        robot_pose_stamped.header.frame_id = costmap_client_->get_global_frame_id();
        robot_pose_stamped.header.stamp = this->now();
        robot_pose_stamped.pose = robot_pose;

        size_t best_length = std::numeric_limits<size_t>::max();
        std::vector<nav_msgs::msg::Path> all_valid_paths;
        for (const auto &goal: goal_candidates) {
            nav_msgs::msg::Path path = planner_->create_plan(robot_pose_stamped, goal);

            if (path.poses.empty()) {
                frontier_filter_->register_failed_goal(goal.pose.position);
                continue;
            }

            size_t path_length = path.poses.size();
            if (path_length < best_length) {
                nearest_goal = goal;
                best_length = path_length;
            }

            all_valid_paths.push_back(path);
        }

        if (visualizer_.has_value()) {
            visualizer_->get()->visualize_plans(all_valid_paths);
        }

        return nearest_goal;
    }

    void Explore::send_goal_to_nav_server(const geometry_msgs::msg::Pose &goal) {
        // update current goal and state
        geometry_msgs::msg::PoseStamped dest;
        dest.header.frame_id = costmap_client_->get_global_frame_id();
        dest.header.stamp = this->now();
        dest.pose = goal;

        // sending goal
        auto req_msg = nav2_msgs::action::NavigateToPose::Goal();
        req_msg.pose = dest;
        req_msg.behavior_tree = bt_file_path_;

        auto send_goal_options = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
        send_goal_options.goal_response_callback = [this](NavGoalHandle::SharedPtr handle) { nav_goal_handle_ = handle; };
        send_goal_options.feedback_callback = [this](NavGoalHandle::SharedPtr, NavAction::Feedback::ConstSharedPtr feedback) {
            handle_nav_feedback(feedback);
        };
        send_goal_options.result_callback = [this,dest](const NavGoalHandle::WrappedResult &result) {
            handle_nav_result(result, dest.pose.position);
        };
        nav_to_pose_client_->async_send_goal(req_msg, send_goal_options);
        RCL_LOG_INFO(get_logger(), "Send Goal x: %f, y: %f", dest.pose.position.x, dest.pose.position.y);
    }

    void Explore::handle_nav_feedback(const std::shared_ptr<const NavAction::Feedback> feedback) {
        update_exploration_state(ExplorationState::MOVING_TO_GOAL);
        double current_distance = feedback->distance_remaining;

        if (current_distance < prev_distance_remaining_) {
            last_progress_ = steady_clock_.now();
        }

        prev_distance_remaining_ = current_distance;

        // check timeout
        if ((steady_clock_.now() - last_progress_).seconds() > progress_timeout_) {
            RCL_LOG_ERROR(get_logger(), "Robot is stuck... cancel current goal!");
            nav_to_pose_client_->async_cancel_all_goals();

            // if a goal is aborted twice, remove it from aborted list and add to black list
            frontier_filter_->register_failed_goal(current_goal_);
        }
    }

    void Explore::handle_nav_result(
        const NavGoalHandle::WrappedResult &result,
        const geometry_msgs::msg::Point &frontier_goal
    ) {
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED: {
                RCL_LOG_INFO(get_logger(), "Goal was successful");
                update_exploration_state(ExplorationState::GOAL_REACHED);

                // if reached aborted goal, remove it from aborted list
                frontier_filter_->register_succeeded_goal(frontier_goal);

                break;
            }
            case rclcpp_action::ResultCode::ABORTED: {
                RCL_LOG_INFO(get_logger(), "Goal was aborted!");
                update_exploration_state(ExplorationState::FAILED_TO_REACH);

                // if a goal is aborted twice, remove it from aborted list and add to black list
                frontier_filter_->register_failed_goal(frontier_goal);
                break;
            }
            case rclcpp_action::ResultCode::CANCELED: {
                RCL_LOG_INFO(get_logger(), "Goal was canceled!");
                update_exploration_state(ExplorationState::FAILED_TO_REACH);

                break;
            }
            case rclcpp_action::ResultCode::UNKNOWN: {
                RCL_LOG_WARN(get_logger(), "Unknown result code from nav2");
                update_exploration_state(ExplorationState::FAILED_TO_REACH);

                break;
            }
        }

        nav_goal_handle_.reset();
    }
} // explore
