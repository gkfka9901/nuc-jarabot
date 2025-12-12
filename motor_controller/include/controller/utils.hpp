//
// Created by cobot on 25. 7. 18.
//

#ifndef UTILS_HPP
#define UTILS_HPP

#include <libserial/SerialPortConstants.h>
#include <rclcpp/logging.hpp>

namespace wm_robotics::motor_controller
{
  inline LibSerial::BaudRate convert_baud_rate(int baud_rate_val)
  {
    rclcpp::Logger logger = rclcpp::get_logger("motor_controller::convert");

    switch (baud_rate_val)
    {
    case 50:
      return LibSerial::BaudRate::BAUD_50;
    case 75:
      return LibSerial::BaudRate::BAUD_75;
    case 110:
      return LibSerial::BaudRate::BAUD_110;
    case 134:
      return LibSerial::BaudRate::BAUD_134;
    case 150:
      return LibSerial::BaudRate::BAUD_150;
    case 200:
      return LibSerial::BaudRate::BAUD_200;
    case 300:
      return LibSerial::BaudRate::BAUD_300;
    case 600:
      return LibSerial::BaudRate::BAUD_600;
    case 1200:
      return LibSerial::BaudRate::BAUD_1200;
    case 1800:
      return LibSerial::BaudRate::BAUD_1800;
    case 2400:
      return LibSerial::BaudRate::BAUD_2400;
    case 4800:
      return LibSerial::BaudRate::BAUD_4800;
    case 9600:
      return LibSerial::BaudRate::BAUD_9600;
    case 19200:
      return LibSerial::BaudRate::BAUD_19200;
    case 38400:
      return LibSerial::BaudRate::BAUD_38400;
    case 57600:
      return LibSerial::BaudRate::BAUD_57600;
    case 115200:
      return LibSerial::BaudRate::BAUD_115200;
    case 230400:
      return LibSerial::BaudRate::BAUD_230400;

#ifdef __linux__
    case 460800:
      return LibSerial::BaudRate::BAUD_460800;
    case 500000:
      return LibSerial::BaudRate::BAUD_500000;
    case 576000:
      return LibSerial::BaudRate::BAUD_576000;
    case 921600:
      return LibSerial::BaudRate::BAUD_921600;
    case 1000000:
      return LibSerial::BaudRate::BAUD_1000000;
    case 1152000:
      return LibSerial::BaudRate::BAUD_1152000;
    case 1500000:
      return LibSerial::BaudRate::BAUD_1500000;
#if __MAX_BAUD > B2000000
    case 2000000:
      return LibSerial::BaudRate::BAUD_2000000;
    case 2500000:
      return LibSerial::BaudRate::BAUD_2500000;
    case 3000000:
      return LibSerial::BaudRate::BAUD_3000000;
    case 3500000:
      return LibSerial::BaudRate::BAUD_3500000;
    case 4000000:
      return LibSerial::BaudRate::BAUD_4000000;
#endif /* __MAX_BAUD */
#endif /* __linux__ */
    default:
      RCLCPP_WARN(logger, "Unsupported baud rate: %d. Defaulting to BAUD_11520.", baud_rate_val);
      return LibSerial::BaudRate::BAUD_115200;
    }
  }

  inline LibSerial::CharacterSize convert_character_size(int char_size_val)
  {
    rclcpp::Logger logger = rclcpp::get_logger("motor_controller::convert");

    switch (char_size_val)
    {
    case 5:
      return LibSerial::CharacterSize::CHAR_SIZE_5;
    case 6:
      return LibSerial::CharacterSize::CHAR_SIZE_6;
    case 7:
      return LibSerial::CharacterSize::CHAR_SIZE_7;
    case 8:
      return LibSerial::CharacterSize::CHAR_SIZE_8;
    default:
      RCLCPP_WARN(logger, "Unsupported character size: %d. Defaulting to CHAR_SIZE_8.", char_size_val);
      return LibSerial::CharacterSize::CHAR_SIZE_8;
    }
  }

  inline LibSerial::FlowControl convert_flow_control(const std::string &flow_control_str)
  {
    rclcpp::Logger logger = rclcpp::get_logger("motor_controller::convert");

    if (flow_control_str == "none")
    {
      return LibSerial::FlowControl::FLOW_CONTROL_NONE;
    }
    else if (flow_control_str == "hardware")
    {
      return LibSerial::FlowControl::FLOW_CONTROL_HARDWARE;
    }
    else if (flow_control_str == "software")
    {
      return LibSerial::FlowControl::FLOW_CONTROL_SOFTWARE;
    }
    else
    {
      RCLCPP_WARN(logger,
                  "Unsupported flow control type: '%s'. Defaulting to "
                  "FLOW_CONTROL_NONE.",
                  flow_control_str.c_str());
      return LibSerial::FlowControl::FLOW_CONTROL_NONE;
    }
  }

  inline LibSerial::Parity convert_parity(const std::string &parity_str)
  {
    rclcpp::Logger logger = rclcpp::get_logger("motor_controller::convert");

    if (parity_str == "none")
    {
      return LibSerial::Parity::PARITY_NONE;
    }
    else if (parity_str == "even")
    {
      return LibSerial::Parity::PARITY_EVEN;
    }
    else if (parity_str == "odd")
    {
      return LibSerial::Parity::PARITY_ODD;
    }
    else
    {
      RCLCPP_WARN(logger, "Unsupported parity string: '%s'. Defaulting to PARITY_NONE.", parity_str.c_str());
      return LibSerial::Parity::PARITY_NONE;
    }
  }

  inline LibSerial::StopBits convert_stop_bits(int stop_bits_val)
  {
    rclcpp::Logger logger = rclcpp::get_logger("motor_controller::convert");

    switch (stop_bits_val)
    {
    case 1:
      return LibSerial::StopBits::STOP_BITS_1;
    case 2:
      return LibSerial::StopBits::STOP_BITS_2;
    default:
      RCLCPP_WARN(logger, "Unsupported stop bits value: %d. Defaulting to STOP_BITS_1.", stop_bits_val);
      return LibSerial::StopBits::STOP_BITS_1;
    }
  }
} // namespace wm_robotics::motor_controller

#endif // UTILS_HPP
