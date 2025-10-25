// Copyright 2023 ros2_control Development Team
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "simple_arm_hardware.hpp"
#include <cmath> 
#include <string>
#include <vector>

#include <iostream>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <limits>

namespace simple_arm
{
  // Template function to parse N values of type T from a string
  void setup_motor(Motor& motor, const std::string& name, const std::string& input) {
      std::stringstream ss(input);
      double min, max, shift, resolution, scale;
      if (ss >> min && ss >> max && ss >> shift && ss >> resolution && ss >> scale) {
        motor.setup(name, min, max, shift, resolution, scale);
        ss >> std::ws; // Attempt to skip any trailing whitespace
        if (!ss.eof()) { // extra garbage
            throw std::runtime_error("Error: Expected exactly 5 double values, but extraneous data was found: " + input + ".");
        }
      } else {
        throw std::runtime_error("Error: Expected exactly 5 double values, but not enough data was found: " + input + ".");
      }
  }
  CallbackReturn RobotSystem::on_init(const hardware_interface::HardwareInfo & info)
  {
    RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Initiating ...please wait...");
    if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS)
    {
      return CallbackReturn::ERROR;
    }
      
    // Initialize your serial ports based on the info.hardware_parameters
    qgp_.setup(info.hardware_parameters.at("qgp_port"), info.hardware_parameters.at("qgp_baud_rate"), info.hardware_parameters.at("qgp_timeout_ms"));

    setup_motor(chest_, "S0", info.hardware_parameters.at("chest_motor"));
    setup_motor(shoulder_, "S1", info.hardware_parameters.at("shoulder_motor"));
    setup_motor(elbow_, "S2", info.hardware_parameters.at("elbow_motor"));
    setup_motor(wrist_, "S3", info.hardware_parameters.at("wrist_motor"));
    setup_motor(hand_, "S4", info.hardware_parameters.at("handle_motor"));
    setup_motor(finger_, "S5", info.hardware_parameters.at("finger_motor"));

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  CallbackReturn RobotSystem::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
  {
    RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Configuring ...please wait...");
    // reset values always when configuring hardware
    for (const auto & [name, descr] : joint_state_interfaces_)
    {
      // RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Configuring joint state %s", name.c_str());
      set_state(name, 0.0);
    }
    for (const auto & [name, descr] : joint_command_interfaces_)
    {
      // RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Configuring joint command %s", name.c_str());
      set_command(name, 0.0);
    }

    try
    {
      qgp_.connect();
    }
    catch (const LibSerial::OpenFailed & ex)
    {
        RCLCPP_FATAL(rclcpp::get_logger("RobotHardwareInterface"), "Failed to open serial port: %s", ex.what());
        return CallbackReturn::ERROR;
    }

    return CallbackReturn::SUCCESS;
  }

  CallbackReturn RobotSystem::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
  {
    RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Activating ...please wait...");

    // FIXME: set step motor to home positions, servo motor to 90 degree.
    qgp_.home();
    qgp_.move_servos(chest_.shift_, shoulder_.shift_, elbow_.shift_, wrist_.shift_, hand_.shift_, finger_.shift_);
    // qgp_.move_servo(chest_.name_, chest_.shift_);
    // qgp_.move_servo(shoulder_.name_, shoulder_.shift_);
    // qgp_.move_servo(elbow_.name_, elbow_.shift_);
    // qgp_.move_servo(wrist_.name_, wrist_.shift_);
    // qgp_.move_servo(hand_.name_, hand_.shift_);
    // qgp_.move_servo(finger_.name_, finger_.shift_);

    RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Successfully activated!");
    return CallbackReturn::SUCCESS;
  }


  CallbackReturn RobotSystem::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) 
  {
    // RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Deactivating ...please wait...");
    
    // TODO: back to home position?
    
    RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Successfully deactivated!");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn RobotSystem::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/)
  {
    // Close your serial ports here
    RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Cleaning up ...please wait...");

    qgp_.disconnect();

    RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Successfully cleaned up!");
    return CallbackReturn::SUCCESS;
  }


  return_type RobotSystem::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
  {
    // FIXME: avoid logging in real time code (read and write in hardware interface, and update in controller)
    // RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Reading from hardware...");

    if (!qgp_.status(chest_.pos_, shoulder_.pos_, elbow_.pos_, wrist_.pos_, hand_.pos_, finger_.pos_))
    {
      return return_type::ERROR;
    }
    // RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Got chest %s, shoulder %s, elbow %s, wrist %s, hand %s, finger %s",
    //   chest_.str().c_str(), shoulder_.str().c_str(), elbow_.str().c_str(), wrist_.str().c_str(), hand_.str().c_str(), finger_.str().c_str());
    return return_type::OK;
  }

  return_type RobotSystem::write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) 
  {
    // RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Writing to hardware...");

    double chest = get_command("chest_joint/position");
    double shoulder = get_command("shoulder_joint/position");
    double elbow = get_command("elbow_joint/position");
    double wrist = get_command("wrist_joint/position");
    double hand = get_command("hand_joint/position");
    double finger = get_command("active_finger_joint/position");
    // RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Check to write chest %f, shoulder %f, elbow %f, wrist %f, hand %f, finger %f", chest, shoulder, elbow, wrist, hand, finger);
    if (chest_.changed(chest) || shoulder_.changed(shoulder) || elbow_.changed(elbow) || wrist_.changed(wrist) || hand_.changed(hand) || finger_.changed(finger))
    {
      RCLCPP_INFO(rclcpp::get_logger("RobotHardwareInterface"), "Writing chest %s (to %.9lf=>%.9lf), shoulder %s (to %.9lf=>%.9lf), elbow %s (to %.9lf=>%.9lf), wrist %s (to %.9lf=>%.9lf), hand %s (to %.9lf=>%.9lf), finger %s (to %.9lf=>%.9lf)",
        chest_.str().c_str(), chest, chest_.encode_cmd(chest), shoulder_.str().c_str(), shoulder, shoulder_.encode_cmd(shoulder), elbow_.str().c_str(), elbow, elbow_.encode_cmd(elbow),
        wrist_.str().c_str(), wrist, wrist_.encode_cmd(wrist), hand_.str().c_str(), hand, hand_.encode_cmd(hand), finger_.str().c_str(), finger, finger_.encode_cmd(finger));
      if (!qgp_.move_servos(chest_.encode_cmd(chest), shoulder_.encode_cmd(shoulder), elbow_.encode_cmd(elbow), wrist_.encode_cmd(wrist), hand_.encode_cmd(hand), finger_.encode_cmd(finger)))
      {
        return return_type::ERROR;
      }
    }

    return return_type::OK;
  }


}  // namespace simple_arm

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(simple_arm::RobotSystem, hardware_interface::SystemInterface)
