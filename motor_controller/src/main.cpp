//
// Created by cobot on 25. 7. 16.
//

#include "controller/motor_controller.hpp"
#include <libserial/SerialPort.h>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<wm_robotics::motor_controller::MotorController>();
  if (node->is_auto_start())
  {
    node->configure();
    node->activate();
  }

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.spin();

  rclcpp::shutdown();

  /*LibSerial::SerialPort port;
  const std::string serial_port_name = "/dev/ttyUSB0";

  // 1. 시리얼 포트 열기
  port.Open(serial_port_name);

  // 2. 기본 시리얼 통신 설정 (LibSerial 메서드 사용)
  port.SetBaudRate(LibSerial::BaudRate::BAUD_38400);
  port.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
  port.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
  port.SetParity(LibSerial::Parity::PARITY_NONE);
  port.SetFlowControl(LibSerial::FlowControl::FLOW_CONTROL_NONE);

  // 4. 데이터 전송
  std::string data_move = "<M01000,00000,00>";
  port.Write(data_move);
  sleep(5); // 5초 대기

  std::string data_stop = "<M00000,00000,00>";
  port.Write(data_stop);
  sleep(1); // 1초 대기

  // 5. 시리얼 포트 닫기
  port.Close();*/
  return 0;
}
