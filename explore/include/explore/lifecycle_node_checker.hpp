//
// Created by wavem on 25. 2. 27.
//

#pragma once

#include "rclcpp/rclcpp.hpp"

#include "lifecycle_msgs/srv/get_state.hpp"

namespace explore {
    class LifecycleNodeChecker {
    public:
        LifecycleNodeChecker(const rclcpp::Node::SharedPtr &node, const std::vector<std::string> &node_list);

        bool is_all_nodes_available();

        std::chrono::duration<double> get_inactive_duration();

    private:
        void check_all_service_server();

        using LifecycleGetStateMessage = lifecycle_msgs::srv::GetState;
        using LifecycleGetStateClient = rclcpp::Client<LifecycleGetStateMessage>;

    protected:
        rclcpp::Node::SharedPtr node_;

        std::vector<std::string> node_list_;
        std::map<std::string, bool> node_activities_;
        std::map<std::string, LifecycleGetStateClient::SharedPtr> get_state_clients_;
        rclcpp::CallbackGroup::SharedPtr cbg_lifecycle_client_;

        rclcpp::TimerBase::SharedPtr checker_timer_;
        rclcpp::CallbackGroup::SharedPtr cbg_timer_;

        std::chrono::steady_clock::time_point last_check_time_{std::chrono::steady_clock::now()};
        std::chrono::duration<double> inactive_duration_{0};
    };
}
