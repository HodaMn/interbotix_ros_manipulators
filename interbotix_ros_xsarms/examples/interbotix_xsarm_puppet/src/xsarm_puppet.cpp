// Copyright 2024 Trossen Robotics
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <algorithm>
#include <memory>
#include <string>

#include "interbotix_xs_msgs/msg/joint_group_command.hpp"
#include "interbotix_xs_msgs/msg/joint_single_command.hpp"
#include "interbotix_xs_msgs/srv/operating_modes.hpp"
#include "interbotix_xs_msgs/srv/register_values.hpp"
#include "interbotix_xs_msgs/srv/robot_info.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

using interbotix_xs_msgs::msg::JointGroupCommand;
using interbotix_xs_msgs::msg::JointSingleCommand;
using interbotix_xs_msgs::srv::OperatingModes;
using interbotix_xs_msgs::srv::RegisterValues;
using interbotix_xs_msgs::srv::RobotInfo;
using sensor_msgs::msg::JointState;

// ---------------------------------------------------------------------------
// Gripper calibration (gripper joint reading, qpos[6]).
// OPEN = reading with the gripper fully open, CLOSE = reading fully closed.
// Measured on leader_solo / follower_solo.
// ---------------------------------------------------------------------------
static constexpr double LEADER_GRIPPER_JOINT_OPEN = 0.8160778284072876;
static constexpr double LEADER_GRIPPER_JOINT_CLOSE = -0.06289321184158325;
static constexpr double FOLLOWER_GRIPPER_JOINT_OPEN = 1.4081944227218628;
static constexpr double FOLLOWER_GRIPPER_JOINT_CLOSE = -0.7086991667747498;

// Follower gripper settings applied at startup (same values as the ALOHA teleop).
static const char * FOLLOWER_GRIPPER_MODE = "current_based_position";
static constexpr int32_t FOLLOWER_GRIPPER_CURRENT_LIMIT = 300;

/**
 * @brief Maps the leader gripper reading to the follower gripper command.
 *
 * Same math as LEADER2FOLLOWER_JOINT_FN in aloha/constants.py, with one
 * addition: the normalized value is clamped to [0, 1], so a leader that is
 * squeezed past its calibrated range cannot command the follower outside its range.
 */
static double leaderToFollowerGripper(double leader_pos)
{
  double normalized =
    (leader_pos - LEADER_GRIPPER_JOINT_CLOSE) /
    (LEADER_GRIPPER_JOINT_OPEN - LEADER_GRIPPER_JOINT_CLOSE);

  normalized = std::clamp(normalized, 0.0, 1.0);

  return FOLLOWER_GRIPPER_JOINT_CLOSE +
         normalized * (FOLLOWER_GRIPPER_JOINT_OPEN - FOLLOWER_GRIPPER_JOINT_CLOSE);
}

// globally available joint_states message
JointState::SharedPtr g_joint_states = std::make_shared<JointState>();

/**
 * @brief Joint state callback function
 * @param msg updated joint states
 */
void joint_state_cb(JointState::SharedPtr msg)
{
  g_joint_states = msg;
}

/**
 * @brief Waits for a future from an async service call and reports success.
 */
template<typename FutureT>
static bool waitForResponse(
  const rclcpp::Node::SharedPtr & node,
  FutureT & future,
  const std::string & what)
{
  if (rclcpp::spin_until_future_complete(
      node->get_node_base_interface(), future, std::chrono::seconds(5)) !=
    rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(node->get_logger(), "Timed out or failed: %s", what.c_str());
    return false;
  }
  return true;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("xsarm_puppet_single");

  // Refuse to run with placeholder calibration values.
  if (LEADER_GRIPPER_JOINT_OPEN == LEADER_GRIPPER_JOINT_CLOSE ||
    FOLLOWER_GRIPPER_JOINT_OPEN == FOLLOWER_GRIPPER_JOINT_CLOSE)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "Gripper calibration values are not set. Edit the GRIPPER_JOINT_* constants in "
      "xsarm_puppet.cpp with your measured values and rebuild.");
    rclcpp::shutdown();
    return 1;
  }

  node->declare_parameter<std::string>("robot_name_leader", "leader");
  node->declare_parameter<std::string>("robot_name_follower", "follower");

  std::string robot_name_leader, robot_name_follower;

  node->get_parameter("robot_name_leader", robot_name_leader);
  node->get_parameter("robot_name_follower", robot_name_follower);

  // Subscribe to the leader robot's joint states and publish those states as joint commands to the
  // follower robot
  auto sub_positions = node->create_subscription<JointState>(
    robot_name_leader + "/joint_states",
    1,
    joint_state_cb);

  auto pub_group = node->create_publisher<JointGroupCommand>(
    robot_name_follower + "/commands/joint_group",
    1);
  auto pub_single = node->create_publisher<JointSingleCommand>(
    robot_name_follower + "/commands/joint_single",
    1);

  // Get some robot info to figure out how many joints the robot has
  auto client_robot_info = node->create_client<RobotInfo>(robot_name_leader + "/get_robot_info");

  // Clients for setting the follower gripper's operating mode and current limit
  auto client_op_modes = node->create_client<OperatingModes>(
    robot_name_follower + "/set_operating_modes");
  auto client_registers = node->create_client<RegisterValues>(
    robot_name_follower + "/set_motor_registers");

  rclcpp::Rate loop_rate(30);
  bool success;

  // Wait for the 'arm_node' to finish initializing
  while (
    (pub_group->get_subscription_count() < 1 || g_joint_states->position.size() < 1) &&
    rclcpp::ok())
  {
    rclcpp::spin_some(node->get_node_base_interface());
    loop_rate.sleep();
  }

  // Get info about the 'arm' group from the first robot
  RobotInfo::Response::SharedPtr res_arm_info;
  auto req_arm_info = std::make_shared<RobotInfo::Request>();
  req_arm_info->cmd_type = "group";
  req_arm_info->name = "arm";
  auto response_arm = client_robot_info->async_send_request(req_arm_info);
  if (rclcpp::spin_until_future_complete(
      node->get_node_base_interface(), response_arm) != rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "Could not get info on the '%s' group.",
      req_arm_info->name.c_str());
    return 1;
  }
  res_arm_info = response_arm.get();

  // Get gripper info from the first robot
  RobotInfo::Response::SharedPtr res_gripper_info;
  auto req_gripper_info = std::make_shared<RobotInfo::Request>();
  req_gripper_info->cmd_type = "single";
  req_gripper_info->name = "gripper";
  auto response_gripper = client_robot_info->async_send_request(req_gripper_info);
  if (rclcpp::spin_until_future_complete(
      node->get_node_base_interface(), response_gripper) != rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "Could not get info on the '%s' joint.",
      req_gripper_info->name.c_str());
    return 1;
  }
  res_gripper_info = response_gripper.get();

  // Set the follower gripper to current-based position mode, so it can reach its
  // physical stop instead of stopping at the firmware's software limit.
  client_op_modes->wait_for_service(std::chrono::seconds(10));
  auto req_mode = std::make_shared<OperatingModes::Request>();
  req_mode->cmd_type = "single";
  req_mode->name = "gripper";
  req_mode->mode = FOLLOWER_GRIPPER_MODE;
  req_mode->profile_type = "velocity";
  req_mode->profile_velocity = 0;
  req_mode->profile_acceleration = 0;
  auto future_mode = client_op_modes->async_send_request(req_mode);
  if (!waitForResponse(node, future_mode, "set gripper operating mode")) {
    return 1;
  }

  // Limit the follower gripper's force by setting the current limit register.
  client_registers->wait_for_service(std::chrono::seconds(10));
  auto req_current = std::make_shared<RegisterValues::Request>();
  req_current->cmd_type = "single";
  req_current->name = "gripper";
  req_current->reg = "Current_Limit";
  req_current->value = FOLLOWER_GRIPPER_CURRENT_LIMIT;
  auto future_current = client_registers->async_send_request(req_current);
  if (!waitForResponse(node, future_current, "set gripper current limit")) {
    return 1;
  }

  RCLCPP_INFO(
    node->get_logger(),
    "Follower gripper set to %s with current limit %d.",
    FOLLOWER_GRIPPER_MODE, static_cast<int>(FOLLOWER_GRIPPER_CURRENT_LIMIT));
  // Find the gripper joint (qpos[6]) in the leader's joint_states by name.
  // get_robot_info reports the left finger's index for the gripper, which is why the
  // commands were based on the finger position instead of the gripper joint.
  size_t gripper_index = 0;
  {
    auto it = std::find(g_joint_states->name.begin(), g_joint_states->name.end(), "gripper");
    if (it == g_joint_states->name.end()) {
      RCLCPP_ERROR(node->get_logger(), "No 'gripper' joint in the leader's joint_states.");
      rclcpp::shutdown();
      return 1;
    }
    gripper_index = static_cast<size_t>(std::distance(g_joint_states->name.begin(), it));
  }

  RCLCPP_INFO(node->get_logger(), "Ready to start puppetting!");

  while (rclcpp::ok()) {
    // put joint positions from the first robot as position commands for the second robot
    auto pos_msg = JointGroupCommand();
    pos_msg.name = "arm";
    for (auto const & index : res_arm_info->joint_state_indices) {
      pos_msg.cmd.push_back(g_joint_states->position.at(index));
    }
    pub_group->publish(pos_msg);

    // same thing, but now for the gripper: map the leader reading into the follower's range
    auto single_msg = JointSingleCommand();
    single_msg.name = "gripper";
    single_msg.cmd = leaderToFollowerGripper(g_joint_states->position.at(gripper_index));
    pub_single->publish(single_msg);

    rclcpp::spin_some(node->get_node_base_interface());
    loop_rate.sleep();
  }
  rclcpp::shutdown();
  return 0;
}
