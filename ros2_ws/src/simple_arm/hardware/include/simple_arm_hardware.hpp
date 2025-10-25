// Adapted from ROS2 Control tutorial

#ifndef SIMPLE_ARM_HARDWARE_HPP_
#define SIMPLE_ARM_HARDWARE_HPP_

#include "cmath"
#include "string"
#include "unordered_map"
#include "vector"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

#include "libserial/SerialPort.h"

#include "motor.hpp"
#include "arduino.hpp"

using hardware_interface::return_type;

namespace simple_arm
{
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class RobotSystem : public hardware_interface::SystemInterface
{

public:
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  return_type write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override;

protected:


  CallbackReturn read_serial(LibSerial::SerialPort & port, std::string result);
  CallbackReturn write_serial(LibSerial::SerialPort & port, std::string message);

  Qgp qgp_;

  Motor chest_;
  Motor shoulder_;
  Motor elbow_;
  Motor wrist_;
  Motor hand_;
  Motor finger_;
};

}  // namespace simple_arm

#endif  // SIMPLE_ARM_HARDWARE_HPP_
