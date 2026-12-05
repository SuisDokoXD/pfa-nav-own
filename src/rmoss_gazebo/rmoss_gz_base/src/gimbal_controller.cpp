// Copyright 2021 RoboMaster-OSS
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

#include "rmoss_gz_base/gimbal_controller.hpp"

#include <memory>
#include <string>
#include <algorithm>
#include <cmath>

namespace rmoss_gz_base
{

GimbalController::GimbalController(
  rclcpp::Node::SharedPtr node,
  Actuator<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_vel_actuator,
  Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_pos_sensor,
  const std::string & controller_name)
: node_(node), gimbal_vel_actuator_(gimbal_vel_actuator), gimbal_pos_sensor_(gimbal_pos_sensor)
{
  // parameter
  declare_pid_parameter(node_, controller_name + ".pitch_pid");
  declare_pid_parameter(node_, controller_name + ".yaw_pid");
  node_->declare_parameter(controller_name + ".yaw_ff_gain", 0.0);
  node_->declare_parameter(controller_name + ".spin_watchdog_timeout_sec", 0.5);
  get_pid_parameter(node_, controller_name + ".pitch_pid", picth_pid_param_);
  get_pid_parameter(node_, controller_name + ".yaw_pid", yaw_pid_param_);
  node_->get_parameter(controller_name + ".yaw_ff_gain", yaw_ff_gain_);
  node_->get_parameter(controller_name + ".spin_watchdog_timeout_sec", spin_watchdog_timeout_sec_);
  set_pitch_pid(picth_pid_param_);
  set_yaw_pid(yaw_pid_param_);
  // sensor callback
  gimbal_pos_sensor->add_callback(
    [this](const rmoss_interfaces::msg::Gimbal & data, const rclcpp::Time & /*stamp*/) {
      cur_yaw_.store(data.yaw, std::memory_order_relaxed);
      cur_pitch_.store(data.pitch, std::memory_order_relaxed);
    });
  // ros pub and sub
  using namespace std::placeholders;
  auto rmoss_gimbal_cmd_topic = "robot_base/gimbal_cmd";
  auto rmoss_gimbal_state_topic = "robot_base/gimbal_state";
  auto gimbal_joint_cmd_topic = "cmd_gimbal_joint";
  auto gimbal_spin_cmd_topic = "cmd_gimbal_spin";
  rmoss_gimbal_state_pub_ = node_->create_publisher<rmoss_interfaces::msg::Gimbal>(
    rmoss_gimbal_state_topic, 10);
  rmoss_gimbal_cmd_sub_ = node_->create_subscription<rmoss_interfaces::msg::GimbalCmd>(
    rmoss_gimbal_cmd_topic, 10, std::bind(&GimbalController::gimbal_cb, this, _1));
  ros_gimbal_cmd_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    gimbal_joint_cmd_topic, 10, std::bind(&GimbalController::gimbal_joint_cb, this, _1));
  gimbal_spin_sub_ = node_->create_subscription<example_interfaces::msg::Float32>(
    gimbal_spin_cmd_topic, 10, std::bind(&GimbalController::gimbal_spin_cb, this, _1));
  // timer
  int pid_rate = 100;
  pid_period_ = std::chrono::milliseconds(1000 / pid_rate);
  controller_timer_ = node_->create_wall_timer(
    pid_period_,
    std::bind(&GimbalController::update, this));
  int publish_rate = 10;
  gimbal_state_timer_ = node_->create_wall_timer(
    std::chrono::milliseconds(1000 / publish_rate),
    std::bind(&GimbalController::gimbal_state_timer_cb, this));
}

void GimbalController::update()
{
  rmoss_interfaces::msg::Gimbal cmd;
  // pid for pitch
  double pitch_err = cur_pitch_.load(std::memory_order_relaxed) - target_pitch_;
  cmd.pitch = picth_pid_.Update(pitch_err, pid_period_);
  // Watchdog: if velocity commands stop arriving (e.g. Nav2/emulator exits), freeze at current
  // world yaw so subsequent Point-LIO IMU_init always runs on a stationary gimbal.
  if (yaw_vel_mode_ && spin_watchdog_timeout_sec_ > 0.0) {
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_spin_cmd_time_).count();
    if (age > spin_watchdog_timeout_sec_) {
      target_yaw_ = cur_yaw_.load(std::memory_order_relaxed);
      target_yaw_vel_ = 0.0;
      yaw_vel_mode_ = false;
      yaw_pid_.Reset();
    }
  }
  const double cur_yaw = cur_yaw_.load(std::memory_order_relaxed);
  const double chassis_wz = chassis_wz_.load(std::memory_order_relaxed);
  double yaw_cmd = 0.0;
  if (yaw_vel_mode_) {
    // Continuous world-frame gimbal spin: JointController tracks exact joint velocity in sim-time
    // while chassis_wz feedforward cancels chassis rotation; keep target_yaw_ synced for bumpless stop.
    target_yaw_ = cur_yaw;
    yaw_cmd = target_yaw_vel_ - yaw_ff_gain_ * chassis_wz;
  } else {
    // pid + chassis yaw-rate feedforward for yaw (decouples gimbal from chassis spin & impacts)
    double yaw_err = cur_yaw - target_yaw_;
    yaw_cmd = yaw_pid_.Update(yaw_err, pid_period_) - yaw_ff_gain_ * chassis_wz;
  }
  cmd.yaw = std::clamp(yaw_cmd, yaw_pid_param_.cmdmin, yaw_pid_param_.cmdmax);
  // set CMD
  gimbal_vel_actuator_->set(cmd);
}

void GimbalController::gimbal_state_timer_cb()
{
  rmoss_interfaces::msg::Gimbal gimbal_pos;
  gimbal_pos.pitch = cur_pitch_.load(std::memory_order_relaxed);
  gimbal_pos.yaw = cur_yaw_.load(std::memory_order_relaxed);
  rmoss_gimbal_state_pub_->publish(gimbal_pos);
}

void GimbalController::gimbal_joint_cb(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  // Using ABSOLUTE_ANGLE
  if (msg->name.size() != msg->position.size()) {
    RCLCPP_ERROR(
      node_->get_logger(), "JointState message name and position arrays are of different sizes");
    return;
  }
  for (size_t i = 0; i < msg->name.size(); ++i) {
    if (msg->name[i] == "gimbal_pitch_joint") {
      target_pitch_ = msg->position[i];
    } else if (msg->name[i] == "gimbal_yaw_joint") {
      yaw_vel_mode_ = false;
      target_yaw_vel_ = 0.0;
      target_yaw_ = msg->position[i];
    }
  }
  // limitation for pitch
  target_pitch_ = std::clamp(target_pitch_, -1.0, 1.0);
}

void GimbalController::gimbal_cb(const rmoss_interfaces::msg::GimbalCmd::SharedPtr msg)
{
  // for pitch
  if (msg->pitch_type == msg->ABSOLUTE_ANGLE) {
    target_pitch_ = msg->position.pitch;
  } else if (msg->pitch_type == msg->RELATIVE_ANGLE) {
    target_pitch_ = cur_pitch_.load(std::memory_order_relaxed) + msg->position.pitch;
  } else {
    RCLCPP_WARN(node_->get_logger(), "pitch cmd type[%d] isn't supported!", msg->pitch_type);
  }
  // limitation for pitch
  target_pitch_ = std::min(target_pitch_, 1.0);
  target_pitch_ = std::max(target_pitch_, -1.0);
  // for yaw
  if (msg->yaw_type == msg->ABSOLUTE_ANGLE) {
    yaw_vel_mode_ = false;
    target_yaw_vel_ = 0.0;
    target_yaw_ = msg->position.yaw;
  } else if (msg->yaw_type == msg->RELATIVE_ANGLE) {
    yaw_vel_mode_ = false;
    target_yaw_vel_ = 0.0;
    target_yaw_ = cur_yaw_.load(std::memory_order_relaxed) + msg->position.yaw;
  } else if (msg->yaw_type == msg->VELOCITY) {
    last_spin_cmd_time_ = std::chrono::steady_clock::now();
    if (std::abs(msg->velocity.yaw) > 1e-4) {
      target_yaw_vel_ = msg->velocity.yaw;
      yaw_vel_mode_ = true;
    } else {
      if (yaw_vel_mode_) {
        target_yaw_ = cur_yaw_.load(std::memory_order_relaxed);
        yaw_pid_.Reset();
      }
      target_yaw_vel_ = 0.0;
      yaw_vel_mode_ = false;
    }
  } else {
    RCLCPP_WARN(node_->get_logger(), "yaw cmd type[%d] isn't supported!", msg->yaw_type);
  }
}

void GimbalController::gimbal_spin_cb(const example_interfaces::msg::Float32::SharedPtr msg)
{
  const double wz = static_cast<double>(msg->data);
  last_spin_cmd_time_ = std::chrono::steady_clock::now();
  if (std::abs(wz) > 1e-4) {
    target_yaw_vel_ = wz;
    yaw_vel_mode_ = true;
  } else {
    if (yaw_vel_mode_) {
      target_yaw_ = cur_yaw_.load(std::memory_order_relaxed);
      yaw_pid_.Reset();
    }
    target_yaw_vel_ = 0.0;
    yaw_vel_mode_ = false;
  }
}

void GimbalController::set_yaw_pid(struct PidParam pid_param)
{
  yaw_pid_param_ = pid_param;
  yaw_pid_.Init(
    pid_param.p, pid_param.i, pid_param.d, pid_param.imax,
    pid_param.imin, pid_param.cmdmax, pid_param.cmdmin, pid_param.offset);
}
void GimbalController::set_pitch_pid(struct PidParam pid_param)
{
  picth_pid_param_ = pid_param;
  picth_pid_.Init(
    pid_param.p, pid_param.i, pid_param.d, pid_param.imax,
    pid_param.imin, pid_param.cmdmax, pid_param.cmdmin, pid_param.offset);
}

void GimbalController::set_chassis_yaw_rate(double wz)
{
  chassis_wz_.store(wz, std::memory_order_relaxed);
}

void GimbalController::reset()
{
  target_pitch_ = 0;
  target_yaw_ = 0;
  target_yaw_vel_ = 0.0;
  yaw_vel_mode_ = false;
  yaw_pid_.Reset();
}

}  // namespace rmoss_gz_base
