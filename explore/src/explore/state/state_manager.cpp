//
// Created by wavem on 25. 5. 26.
//

#include "explore/state/state_manager.hpp"

#include <rclcpp_action/create_client.hpp>

#include "explore/logger.hpp"

namespace explore::state {
    StateManager::StateManager(const rclcpp::Node::SharedPtr &node): node_(node) {
        // callback group & clients options
        cbg_state_manager_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        rclcpp::SubscriptionOptions sub_options;
        sub_options.callback_group = cbg_state_manager_;

        // publishers
        state_publisher_ = node->create_publisher<std_msgs::msg::UInt8>(
            "explore_status",
            rclcpp::QoS(1).transient_local().reliable()
        );

        // subscriptions
        cmd_subscription_ = node->create_subscription<std_msgs::msg::Bool>(
            "/cmd_explore",
            rclcpp::QoS(10).transient_local().reliable(),
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
                this->cmd_explore_callback(msg);
                this->external_cmd_explore_callback_(msg);
            },
            sub_options
        );

        timer_ = node->create_wall_timer(
            std::chrono::seconds(1),
            [this] { main_loop(); },
            cbg_state_manager_);
    }

    void StateManager::main_loop() {
        publish_state();
    }

    void StateManager::publish_state() {
        std_msgs::msg::UInt8 msg;
        if (has_flags(COMPLETE)) {
            msg.data = 4; // complete
        } else if (has_flags(ERROR)) {
            msg.data = 5; // error
        } else if (has_flags(ACTIVE)) {
            msg.data = 3; // running
        } else if (has_been_active_ && !has_flags(ACTIVE)) {
            msg.data = 2; // paused
        } else if (!has_been_active_ && has_flags(READY)) {
            msg.data = 1; // waiting for start command
        } else {
            msg.data = 0; // not ready
        }

        state_publisher_->publish(msg);
    }

    uint32_t StateManager::get_state() const {
        return state_;
    }

    void StateManager::set_moving_state(const uint32_t flag) {
        clear_state(MOVING_ACTIVE | MOVING_DONE | MOVING_FAILED);
        set_state(flag);
    }

    void StateManager::set_cmd_explore_callback(const std::function<void(const std_msgs::msg::Bool::SharedPtr &)> &callback) {
        external_cmd_explore_callback_ = callback;
    }

    void StateManager::cmd_explore_callback(const std_msgs::msg::Bool::SharedPtr &msg) {
        RCLCPP_INFO(node_->get_logger(), "cmd_explore received! data: %s", msg->data ? "true" : "false");
        if (msg->data) {
            set_state(ACTIVE);
            has_been_active_ = true;
        } else {
            clear_state(ACTIVE);
        }
    }
}
