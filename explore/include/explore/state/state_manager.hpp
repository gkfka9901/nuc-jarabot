//
// Created by wavem on 25. 5. 26.
//

#pragma once

#include "explore/state/state.hpp"
#include "explore/lifecycle_node_checker.hpp"
#include "explore/warm_up_client.hpp"

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/bool.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"

#include <unordered_map>

namespace explore::state {
    class StateManager {
    public:
        StateManager(const rclcpp::Node::SharedPtr &node);

        ~StateManager() = default;

        uint32_t get_state() const;

        void set_moving_state(const uint32_t flag);
        void set_cmd_explore_callback(const std::function<void(const std_msgs::msg::Bool::SharedPtr &)> &callback);

    private:
        void main_loop();

        void publish_state();
        bool check_ready();

        void cmd_explore_callback(const std_msgs::msg::Bool::SharedPtr &msg);

        using NavAction = nav2_msgs::action::NavigateToPose;
        using NavGoalHandle = rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>;
        using NavCancelResponse = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::CancelResponse;

    protected:
        void set_state(const uint32_t flag) { state_ |= flag; }
        void clear_state(const uint32_t flag) { state_ &= ~flag; }

        bool has_flags(const uint32_t flags) { return (state_ & flags) == flags; }
        bool has_any_flag(const uint32_t flags) { return (state_ & flags) != 0; }

        rclcpp::Node::SharedPtr node_;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::CallbackGroup::SharedPtr cbg_state_manager_;

        rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr state_publisher_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr cmd_subscription_;

        std::shared_ptr<LifecycleNodeChecker> lifecycle_node_checker_;
        std::shared_ptr<WarmUpClient> warm_up_client_;

        // external callbacks
        std::function<void(const std_msgs::msg::Bool::SharedPtr &)> external_cmd_explore_callback_;

        // state
        uint32_t state_ = NONE;
        bool has_been_active_ = false;
        static const std::unordered_map<uint32_t, std::string> bit_to_name_;
    };
}
