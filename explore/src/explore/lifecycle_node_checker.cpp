//
// Created by wavem on 25. 2. 27.
//

#include "explore/lifecycle_node_checker.hpp"
#include "explore/logger.hpp"

namespace explore {
    LifecycleNodeChecker::LifecycleNodeChecker(
        const rclcpp::Node::SharedPtr &node,
        const std::vector<std::string> &node_list
    ): node_(node), node_list_(node_list) {
        cbg_lifecycle_client_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        cbg_timer_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

        for (const std::string &node_name: node_list) {
            std::string service_name = "/" + node_name + "/get_state";
            RCL_LOG_INFO(node_->get_logger(), "Creating client for %s", service_name.c_str());
            LifecycleGetStateClient::SharedPtr client = node_->create_client<lifecycle_msgs::srv::GetState>(
                service_name,
                rmw_qos_profile_services_default,
                cbg_lifecycle_client_
            );

            get_state_clients_[node_name] = client;
            node_activities_[node_name] = false;
        }

        checker_timer_ = node->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&LifecycleNodeChecker::check_all_service_server, this),
            cbg_timer_
        );
    }

    std::chrono::duration<double> LifecycleNodeChecker::get_inactive_duration() {
        return inactive_duration_;
    }

    bool LifecycleNodeChecker::is_all_nodes_available() {
        // if a node is not activated, return false
        for (auto &node_activity: node_activities_) {
            if (!node_activity.second) {
                return false;
            }
        }
        return true;
    }

    void LifecycleNodeChecker::check_all_service_server() {
        auto now = std::chrono::steady_clock::now();

        for (const std::string &node_name: node_list_) {
            LifecycleGetStateClient::SharedPtr client = get_state_clients_[node_name];
            if (!client->service_is_ready()) {
                node_activities_[node_name] = false;
                RCL_LOG_WARN(node_->get_logger(), "%s/get_state service is not ready...", node_name.c_str());
                continue;
            }

            auto req = std::make_shared<lifecycle_msgs::srv::GetState::Request>();
            client->async_send_request(req, [this, node_name](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture future) {
                if (future.valid()) {
                    uint8_t state = future.get()->current_state.id;
                    bool is_active = state == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
                    node_activities_[node_name] = is_active;

                    if (!is_active) RCL_LOG_WARN(node_->get_logger(), "%s is not active...", node_name.c_str());
                } else {
                    node_activities_[node_name] = false;
                    RCL_LOG_WARN(node_->get_logger(), "[%s/get_state] Invalid future", node_name.c_str());
                }
            });
        }

        if (!is_all_nodes_available()) {
            inactive_duration_ += now - last_check_time_;
        }
        last_check_time_ = now;
    }
}
