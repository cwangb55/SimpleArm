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

#include "simple_arm_controller.hpp"

#include <stddef.h>
#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

using config_type = controller_interface::interface_configuration_type;

namespace simple_arm
{
  // NOTE: The simple simple_arm arms and wrist have no feedback. The stepper motors will be controlled with fixed speed, and there is no control on mg90s servo motor.
  // FIXME: For simple joint trajectory, we can indeed directly use the built-in one; 
  //        But for the gripper, we need to control it with position feedback. 
  //        Indeed, potentiometer position might not be accurate either. If position is not changing, 
  //        we shall stop, and retract a bit, retry and see whether position change. The objective is to grasp the object without burnning the motor.
  //  I likely need to crate my own gripper controller, and include it with the built-in joint-trajectory controller as children here.
  RobotController::RobotController() : controller_interface::ControllerInterface() {}

  controller_interface::CallbackReturn RobotController::on_init()
  {
    RCLCPP_INFO(get_node()->get_logger(), "on_init");
    // should have error handling
    joint_names_ = auto_declare<std::vector<std::string>>("joints", joint_names_);
    command_interface_types_ =
      auto_declare<std::vector<std::string>>("command_interfaces", command_interface_types_);
    state_interface_types_ =
      auto_declare<std::vector<std::string>>("state_interfaces", state_interface_types_);

    // RCLCPP_INFO(get_node()->get_logger(), ("DEBUG: init assign point_interp_.positions, size="+ std::to_string(joint_names_.size())).c_str());

    point_interp_.positions.assign(joint_names_.size(), 0);
    // point_interp_.velocities.assign(joint_names_.size(), 0);

    return CallbackReturn::SUCCESS;
  }

  controller_interface::InterfaceConfiguration RobotController::command_interface_configuration() const
  {
    controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};

    // FIXME: what if different joint use different command interface?
    conf.names.reserve(joint_names_.size() * command_interface_types_.size());
    for (const auto & joint_name : joint_names_)
    {
      for (const auto & interface_type : command_interface_types_)
      {
        conf.names.push_back(joint_name + "/" + interface_type);
      }
    }

    return conf;
  }

  controller_interface::InterfaceConfiguration RobotController::state_interface_configuration() const
  {
    controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};

    // FIXME: what if different joint use different state  interface?
    conf.names.reserve(joint_names_.size() * state_interface_types_.size());
    for (const auto & joint_name : joint_names_)
    {
      for (const auto & interface_type : state_interface_types_)
      {
        conf.names.push_back(joint_name + "/" + interface_type);
      }
    }

    return conf;
  }

  controller_interface::CallbackReturn RobotController::on_configure(const rclcpp_lifecycle::State &)
  {
    RCLCPP_INFO(get_node()->get_logger(), "on_configure");
    auto callback =
      [this](const std::shared_ptr<trajectory_msgs::msg::JointTrajectory> traj_msg) -> void
    {
      RCLCPP_INFO(get_node()->get_logger(), "Received new trajectory.");
      traj_msg_external_point_ptr_.writeFromNonRT(traj_msg);
      new_msg_ = true;
    };

    joint_command_subscriber_ =
      get_node()->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "~/joint_trajectory", rclcpp::SystemDefaultsQoS(), callback);

    return CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn RobotController::on_activate(const rclcpp_lifecycle::State &)
  {
    RCLCPP_INFO(get_node()->get_logger(), "on_activate");

    // clear out vectors in case of restart
    joint_position_command_interface_.clear();
    joint_position_state_interface_.clear();

    // assign command interfaces
    for (auto & interface : command_interfaces_)
    {
      command_interface_map_[interface.get_interface_name()]->push_back(interface);
    }

    // assign state interfaces
    for (auto & interface : state_interfaces_)
    {
      state_interface_map_[interface.get_interface_name()]->push_back(interface);
    }

    return CallbackReturn::SUCCESS;
  }

  void interpolate_point(
    const trajectory_msgs::msg::JointTrajectoryPoint & point_1,
    const trajectory_msgs::msg::JointTrajectoryPoint & point_2,
    trajectory_msgs::msg::JointTrajectoryPoint & point_interp, double delta)
  {
    for (size_t i = 0; i < point_1.positions.size(); i++)
    {
      point_interp.positions[i] = delta * point_2.positions[i] + (1.0 - delta) * point_1.positions[i];
    }
    // for (size_t i = 0; i < point_1.positions.size(); i++)
    // {
    //   point_interp.velocities[i] =
    //     delta * point_2.velocities[i] + (1.0 - delta) * point_1.velocities[i];
    // }
  }

  void interpolate_trajectory_point(
    const trajectory_msgs::msg::JointTrajectory & traj_msg, const rclcpp::Duration & cur_time,
    trajectory_msgs::msg::JointTrajectoryPoint & point_interp, bool & reached_end)
  {
    double traj_len = static_cast<double>(traj_msg.points.size());
    auto last_time = traj_msg.points.back().time_from_start;
    double total_time = last_time.sec + last_time.nanosec * 1E-9;
    double cur_time_sec = cur_time.seconds();
    reached_end = (cur_time_sec >= total_time);

    // If we reached the end of the trajectory, set the velocities to zero.
    if (reached_end)
    {
      point_interp.positions = traj_msg.points.back().positions;
      // std::fill(point_interp.velocities.begin(), point_interp.velocities.end(), 0.0);
      return;
    }

    size_t ind =
      static_cast<size_t>(cur_time_sec * (traj_len / total_time));  // Assumes evenly spaced points.
    ind = std::min(ind, static_cast<size_t>(traj_len) - 2);
    double delta = std::min(cur_time_sec - static_cast<double>(ind) * (total_time / traj_len), 1.0);
    interpolate_point(traj_msg.points[ind], traj_msg.points[ind + 1], point_interp, delta);
  }

  controller_interface::return_type RobotController::update(
    const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
  {
    if (new_msg_)
    {
      trajectory_msg_ = *traj_msg_external_point_ptr_.readFromRT();
      start_time_ = time;
      new_msg_ = false;
    }

    if (trajectory_msg_ != nullptr)
    {
      bool reached_end;
      interpolate_trajectory_point(*trajectory_msg_, time - start_time_, point_interp_, reached_end);

      // If we have reached the end of the trajectory, reset it..
      if (reached_end)
      {
        RCLCPP_INFO(get_node()->get_logger(), "Trajectory execution complete.");
        trajectory_msg_.reset();
      }

      for (size_t i = 0; i < joint_position_command_interface_.size(); i++)
      {
        // RCLCPP_INFO(get_node()->get_logger(), "Set %s command %f", joint_position_command_interface_[i].get().get_name().c_str(),
        //   point_interp_.positions[i]);
        if (!joint_position_command_interface_[i].get().set_value(point_interp_.positions[i]))
        {
          RCLCPP_ERROR(get_node()->get_logger(), "Failed to set position value for index %ld", i);
        }
      }
    }

    return controller_interface::return_type::OK;
  }

  controller_interface::CallbackReturn RobotController::on_deactivate(const rclcpp_lifecycle::State &)
  {
    RCLCPP_INFO(get_node()->get_logger(), "on_deactivate");
    release_interfaces();

    return CallbackReturn::SUCCESS;
  }

}  // namespace simple_arm

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  simple_arm::RobotController, controller_interface::ControllerInterface)
