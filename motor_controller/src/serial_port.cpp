//
// Created by cobot on 25. 7. 23.
//

#define EXPECTED_ENCODER_DATA_LEN 15
#define MAX_ENCODER_VALUE = 9999
#define ENCODER_RANGE = 10000

#include "controller/serial_port.hpp"
#include "controller/utils.hpp"

#include <fmt/format.h>

namespace wm_robotics::motor_controller
{
  SerialPort::SerialPort() {}

  void SerialPort::open()
  {
    if (port_.IsOpen())
    {
      return;
    }

    port_.Open(options_.port_name);
    port_.SetParity(convert_parity(options_.parity));
    port_.SetFlowControl(convert_flow_control(options_.flow_control));
    port_.SetBaudRate(convert_baud_rate(options_.baud_rate));
    port_.SetCharacterSize(convert_character_size(options_.char_size));
    port_.SetStopBits(convert_stop_bits(options_.stop_bits));
  }

  void SerialPort::reopen()
  {
    if (port_.IsOpen())
    {
      port_.Close();
    }

    open();
  }

  void SerialPort::close()
  {
    if (port_.IsOpen())
    {
      port_.Close();
    }
  }

  void SerialPort::send_motor_control_data(const MotorControl &control)
  {
    std::string data = fmt::format("<M{}{:04},{}{:04},00>", control.left_dir, control.left_speed, control.right_dir,
                                   control.right_speed);
    port_.Write(data);
  }

  void SerialPort::send_motor_stop_data()
  {
    MotorControl ctrl{};
    ctrl.left_speed = 0;
    ctrl.right_speed = 0;

    send_motor_control_data(ctrl);
  }

  bool SerialPort::read_encoder_data(EncoderCount &output)
  {
    // checking port is open and there is available data
    if (!port_.IsOpen() || !port_.IsDataAvailable())
    {
      return false;
    }

    // checking received data is empty
    std::string received_data;
    port_.Read(received_data, port_.GetNumberOfBytesAvailable());
    if (received_data.empty())
    {
      return false;
    }

    // check separators
    size_t stx_pos = received_data.find("<");
    if (stx_pos == std::string::npos || received_data.length() < stx_pos + EXPECTED_ENCODER_DATA_LEN)
    {
      return false;
    }

    std::string message_segment = received_data.substr(stx_pos, EXPECTED_ENCODER_DATA_LEN);
    if (message_segment[1] != 'C' || message_segment[6] != ',' || message_segment[11] != ',' ||
        message_segment[14] != '>')
    {
      return false;
    }

    std::string left_count_str = message_segment.substr(2, 4);
    std::string right_count_str = message_segment.substr(7, 4);

    output.left_counts = std::stoi(left_count_str);
    output.right_counts = std::stoi(right_count_str);

    return true;
  }

  void SerialPort::set_options(const SerialPortOptions &options) { this->options_ = options; }

  SerialPortOptions SerialPort::get_options() const { return this->options_; }

} // namespace wm_robotics::motor_controller