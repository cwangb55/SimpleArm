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

# include <cmath>

#include <kdl/chainfksolverpos_recursive.hpp>
// #include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

std::string get_joint_str(double t, trajectory_msgs::msg::JointTrajectory& trajectory_msg, trajectory_msgs::msg::JointTrajectoryPoint& point)
{
  std::stringstream ss;
  ss << "Point at t=" << std::fixed << std::setprecision(9) << t << ": ";
  for (size_t j = 0; j < trajectory_msg.joint_names.size(); ++j) {
      ss << trajectory_msg.joint_names[j] << "=" << std::fixed << std::setprecision(9) << point.positions[j] << " ";
  }
  return ss.str();
}
void publish(rclcpp::Logger& logger, double t, trajectory_msgs::msg::JointTrajectory& trajectory_msg, KDL::JntArray& joints, std::initializer_list<double> values) 
{
  // // Create a new trajectory point
  trajectory_msgs::msg::JointTrajectoryPoint point;
  int count = 0;
  for (double v: values) {
    point.positions.push_back(v);
    joints(count++) = v;
  }
  point.time_from_start = rclcpp::Duration::from_nanoseconds(static_cast<rcl_duration_value_t>(t * 1E9));
  RCLCPP_INFO(logger, "%s", get_joint_str(t, trajectory_msg, point).c_str());
  trajectory_msg.points.push_back(point);
}

void ik_publish(rclcpp::Logger& logger, double t, KDL::ChainIkSolverPos_LMA* ik_solver, unsigned int nrOfJoints, trajectory_msgs::msg::JointTrajectory& trajectory_msg, KDL::JntArray& initial_joints, double x, double y, double z, double roll, double pitch, double yaw) 
{
  KDL::Frame target_pose(KDL::Rotation::RPY(roll, pitch, yaw), KDL::Vector(x, y, z));
  RCLCPP_INFO(logger, "Target pos x=%.9lf, y=%.9lf, z=%.9lf, roll=%.9lf, pitch=%.9lf, yaw=%.9lf", x, y, z, roll, pitch, yaw);

  // Solve the inverse kinematics
  KDL::JntArray joint_positions(nrOfJoints);
  int ik_status = ik_solver->CartToJnt(initial_joints, target_pose, joint_positions);
  
  if (ik_status < 0) {
    RCLCPP_ERROR(logger, "IK solver failed to find a solution at t=%.2f! KDL status code: %d", t, ik_status);
    return; // Skip this point if IK fails
  }
  
  // Update initial joints for next iteration to help the solver converge
  initial_joints = joint_positions;

  // // Create a new trajectory point
  trajectory_msgs::msg::JointTrajectoryPoint point;
  for (unsigned int j=0; j<nrOfJoints; j++)
  {
    point.positions.push_back(joint_positions(j));
  }

  point.time_from_start = rclcpp::Duration::from_nanoseconds(static_cast<rcl_duration_value_t>(t * 1E9));
  // RCLCPP_INFO(logger, "Point time from start %d sec, %u", point.time_from_start.sec, point.time_from_start.nanosec);

  RCLCPP_INFO(logger, "%s", get_joint_str(t, trajectory_msg, point).c_str());
  trajectory_msg.points.push_back(point);
}

void print_pos(rclcpp::Logger& logger, KDL::ChainFkSolverPos_recursive &fk_solver, KDL::JntArray& joints, KDL::Frame& pose, const std::string& context)
{
  int status = fk_solver.JntToCart(joints, pose);
  if (status >= 0) {
    double roll, pitch, yaw;
    pose.M.GetRPY(roll, pitch, yaw);
    RCLCPP_INFO(logger, "%s pos x=%.9lf, y=%.9lf, z=%.9lf, roll=%.9lf, pitch=%.9lf, yaw=%.9lf", context.c_str(), pose.p.x(), pose.p.y(), pose.p.z(), roll, pitch, yaw);
  } else {
    RCLCPP_ERROR(logger, "Forward Kinematics failed with status: %d", status);
  }
}
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("send_trajectory");
  auto pub = node->create_publisher<trajectory_msgs::msg::JointTrajectory>(
    "/simple_arm_controller/joint_trajectory", 10);

  // get robot description
  auto robot_param = rclcpp::Parameter();
  node->declare_parameter("robot_description", rclcpp::ParameterType::PARAMETER_STRING);
  node->get_parameter("robot_description", robot_param);
  auto robot_description = robot_param.as_string();

  // create kinematic chain and inverse kinematic solver
  KDL::Tree robot_tree;
  KDL::Chain chain;
  kdl_parser::treeFromString(robot_description, robot_tree);
  robot_tree.getChain("base_link", "hand_link", chain);
  unsigned int nrOfJoints = chain.getNrOfSegments();
  auto ik_solver_ = std::make_unique<KDL::ChainIkSolverPos_LMA>(chain); // , 1E-4, 1000, 1E-4);

  // prepare trajectory message
  trajectory_msgs::msg::JointTrajectory trajectory_msg;
  trajectory_msg.header.stamp = node->now();
  for (unsigned int i = 0; i < chain.getNrOfSegments(); i++)
  {
    auto joint = chain.getSegment(i).getJoint();
    if (joint.getType() != KDL::Joint::Fixed)
    {
      trajectory_msg.joint_names.push_back(joint.getName());
    }
  }

  // Initial joint positions for the solver
  KDL::JntArray initial_joints(chain.getNrOfSegments());
  for (unsigned int i=0; i<chain.getNrOfSegments(); i++)
  {
    initial_joints(i) = 0; // -0.0001*i; // 0 will put the robot into singular state (inner and outer arm aligned)??
    RCLCPP_INFO(node->get_logger(), "Set initial joints(%d)%.9lf", i, initial_joints(i));
  }


  rclcpp::Logger logger = node->get_logger();
  // KDL::ChainFkSolverPos_recursive fk_solver(chain);
  // KDL::Frame pose; // Output: Will hold the Cartesian position and orientation
  // print_pos(logger, fk_solver, initial_joints, pose, "Initial hand pose ");
  // KDL::JntArray joints(chain.getNrOfSegments());
  // publish(logger, 0.1, trajectory_msg, joints, {0, -0.02, 0.04, 0, 0}); 
  // print_pos(logger, fk_solver, joints, pose, "pose1 ");
  // publish(logger, 0.2, trajectory_msg, joints, {0, -0.04, 0.06, 0, 0});
  // print_pos(logger, fk_solver, joints, pose, "pose2 ");
  // publish(logger, 0.3, trajectory_msg, joints, {0, -0.08, 0.08, 0, 0});
  // print_pos(logger, fk_solver, joints, pose, "pose2 ");
  // publish(logger, 0.4, trajectory_msg, joints, {0, -0.16, 0.16, 0, 0});
  // print_pos(logger, fk_solver, joints, pose, "pose2 ");
  // publish(logger, 1, trajectory_msg, joints, {0, 0.001, 0.002, 0.003, 0});
  // print_pos(logger, fk_solver, joints, pose, "Initial hand pose ");

  // from`ros2 run tf2_ros tf2_echo base_link hand_link`
  double ix = -0.0065;
  double iy = 0.0113;
  double iz =  0.376;
  double iroll = 0; // - M_PI_2;
  double ipitch = 0;
  double iyaw = 0; // M_PI_2;

  for (double t = 0; t < 2; t += 0.1)
  {
    ik_publish(logger, t, ik_solver_.get(), nrOfJoints, trajectory_msg, initial_joints, ix, iy, iz-0.02-t*0.02, iroll, ipitch, iyaw);
  }
  for (double t = 2; t < 4; t += 0.1)
  {
    ik_publish(logger, t, ik_solver_.get(), nrOfJoints, trajectory_msg, initial_joints, ix-0.02+0.01*t, iy, iz-0.06, iroll, ipitch, iyaw);
  }
  for (double t = 4; t < 6; t += 0.1)
  {
    ik_publish(logger, t, ik_solver_.get(), nrOfJoints, trajectory_msg, initial_joints, ix-0.02+0.01*4, iy-0.04+0.01*t, iz-0.06, iroll, ipitch, iyaw);
  }
  

  pub->publish(trajectory_msg);
  // while (rclcpp::ok())
  // {
  //   pub->publish(trajectory_msg);
  //   std::this_thread::sleep_for(std::chrono::seconds(3)); 
  // }

  return 0;
}
