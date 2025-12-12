//
// Created by cobot on 25. 7. 23.
//

#ifndef SERIAL_PORT_HPP
#define SERIAL_PORT_HPP

#include <libserial/SerialPort.h>
#include <string>

#include "controller/motor_data.hpp"

namespace wm_robotics::motor_controller
{

  struct SerialPortOptions
  {
    std::string port_name;
    std::string parity;
    std::string flow_control;
    int baud_rate;
    int char_size;
    int stop_bits;
  };

  class SerialPort
  {
  public:
    explicit SerialPort();

    void open();
    void reopen();
    void close();

    void set_options(const SerialPortOptions &options);
    SerialPortOptions get_options() const;

    void send_motor_control_data(const MotorControl &control);
    void send_motor_stop_data();
    bool read_encoder_data(EncoderCount &output);

  private:
    LibSerial::SerialPort port_;
    SerialPortOptions options_;
  };

} // namespace wm_robotics::motor_controller

#endif // SERIAL_PORT_HPP
