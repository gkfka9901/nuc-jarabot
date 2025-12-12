//
// Created by wavem on 25. 3. 1.
//

#pragma once

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/client.hpp"

#include "explore_msgs/action/warmup.hpp"

#include "explore/frontier/frontier_search.hpp"

namespace explore {
    enum class WarmingUpState {
        IDLE,
        WARMING_UP,
        COMPLETED
    };

    class WarmUpClient {
    public:
        WarmUpClient(const rclcpp::Node::SharedPtr &node);
        ~WarmUpClient() = default;

        bool is_warm_up_server_ready();
        void start_warming_up();
        WarmingUpState get_warming_up_state() const;

        void update_frontiers(const std::vector<Frontier> &frontiers);

    private:
        using WarmUpAction = explore_msgs::action::Warmup;
        using WarmUpGoalHandle = rclcpp_action::ClientGoalHandle<explore_msgs::action::Warmup>;

        void send_warm_up_request(bool use_angle);

        void warm_up_response_callback(const WarmUpGoalHandle::SharedPtr &goal_handle);
        void warm_up_feedback_callback(WarmUpGoalHandle::SharedPtr, const std::shared_ptr<const WarmUpAction::Feedback> feedback);
        void warm_up_result_callback(const WarmUpGoalHandle::WrappedResult &result);

        void check_feedback_timeout();

        rclcpp::Node::SharedPtr node_;

        rclcpp_action::Client<explore_msgs::action::Warmup>::SharedPtr client_;
        rclcpp::CallbackGroup::SharedPtr cbg_warm_up_;

        rclcpp::Time last_feedback_receive_time_;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::CallbackGroup::SharedPtr cbg_timer_;
        rclcpp::Clock steady_clock_;

        std::vector<Frontier> frontiers_;

        int warm_up_count_;
        WarmingUpState state_;

        // parameters
        int max_warm_up_num_;
        int min_frontier_num_;
        bool use_angle_;
    };

}

