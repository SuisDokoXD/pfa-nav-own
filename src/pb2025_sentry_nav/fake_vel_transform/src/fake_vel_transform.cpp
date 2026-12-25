// Copyright 2025 Lihan Chen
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

#include "fake_vel_transform/fake_vel_transform.hpp"

#include <algorithm>
#include <cmath>

#include "fake_vel_transform/spin_phase_compensation.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace fake_vel_transform
{

constexpr double EPSILON = 1e-5;
constexpr double CONTROLLER_TIMEOUT = 0.5;
constexpr double TUNNEL_RECOVERY_CONTROLLER_TIMEOUT = 0.20;
constexpr double TUNNEL_ALIGN_TIMEOUT = 1.0;

FakeVelTransform::FakeVelTransform(const rclcpp::NodeOptions & options)
: Node("fake_vel_transform", options)
{
  RCLCPP_INFO(get_logger(), "Start FakeVelTransform!");

  this->declare_parameter<std::string>("robot_base_frame", "gimbal_link");
  this->declare_parameter<std::string>("fake_robot_base_frame", "gimbal_link_fake");
  this->declare_parameter<std::string>("odom_topic", "odom");
  this->declare_parameter<std::string>("local_plan_topic", "local_plan");
  this->declare_parameter<std::string>("cmd_spin_topic", "cmd_spin");
  this->declare_parameter<std::string>("input_cmd_vel_topic", "");
  this->declare_parameter<std::string>("output_cmd_vel_topic", "");
  this->declare_parameter<std::string>("override_active_topic", "cmd_vel_override_active");
  this->declare_parameter<std::string>("override_cmd_vel_topic", "cmd_vel_override");
  this->declare_parameter<std::string>("align_wz_active_topic", "cmd_align_wz_active");
  this->declare_parameter<std::string>("align_wz_topic", "cmd_align_wz");
  this->declare_parameter<std::string>("tunnel_align_topic", "tunnel_align");
  this->declare_parameter<float>("init_spin_speed", 0.0);
  this->declare_parameter<double>("override_timeout_sec", 0.5);
  this->declare_parameter<double>("spin_latency_lead_sec", 0.0);
  this->declare_parameter<bool>("publish_cmd_vel_on_receive", true);

  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("fake_robot_base_frame", fake_robot_base_frame_);
  this->get_parameter("odom_topic", odom_topic_);
  this->get_parameter("local_plan_topic", local_plan_topic_);
  this->get_parameter("cmd_spin_topic", cmd_spin_topic_);
  this->get_parameter("input_cmd_vel_topic", input_cmd_vel_topic_);
  this->get_parameter("output_cmd_vel_topic", output_cmd_vel_topic_);
  this->get_parameter("override_active_topic", override_active_topic_);
  this->get_parameter("override_cmd_vel_topic", override_cmd_vel_topic_);
  this->get_parameter("align_wz_active_topic", align_wz_active_topic_);
  this->get_parameter("align_wz_topic", align_wz_topic_);
  this->get_parameter("tunnel_align_topic", tunnel_align_topic_);
  this->get_parameter("init_spin_speed", spin_speed_);
  this->get_parameter("override_timeout_sec", override_timeout_sec_);
  this->get_parameter("spin_latency_lead_sec", spin_latency_lead_sec_);
  this->get_parameter("publish_cmd_vel_on_receive", publish_cmd_vel_on_receive_);

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  cmd_vel_chassis_pub_ =
    this->create_publisher<geometry_msgs::msg::Twist>(output_cmd_vel_topic_, 1);

  cmd_spin_sub_ = this->create_subscription<example_interfaces::msg::Float32>(
    cmd_spin_topic_, 1, std::bind(&FakeVelTransform::cmdSpinCallback, this, std::placeholders::_1));
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    input_cmd_vel_topic_, 10,
    std::bind(&FakeVelTransform::cmdVelCallback, this, std::placeholders::_1));
  override_active_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    override_active_topic_, 10,
    std::bind(&FakeVelTransform::overrideActiveCallback, this, std::placeholders::_1));
  override_cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    override_cmd_vel_topic_, 10,
    std::bind(&FakeVelTransform::overrideCmdVelCallback, this, std::placeholders::_1));
  align_wz_active_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    align_wz_active_topic_, 10,
    std::bind(&FakeVelTransform::alignWzActiveCallback, this, std::placeholders::_1));
  align_wz_sub_ = this->create_subscription<example_interfaces::msg::Float32>(
    align_wz_topic_, 10,
    std::bind(&FakeVelTransform::alignWzCallback, this, std::placeholders::_1));
  tunnel_align_sub_ = this->create_subscription<geometry_msgs::msg::Vector3>(
    tunnel_align_topic_, 10,
    std::bind(&FakeVelTransform::tunnelAlignCallback, this, std::placeholders::_1));

  if (publish_cmd_vel_on_receive_) {
    // Low-latency direct subscriptions: avoids 2x redundant cmd_vel publishing and eliminates the
    // 100-message ApproximateTime Path buffer when cmd_vel is already published on receive.
    direct_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, 10,
      std::bind(&FakeVelTransform::odometryCallback, this, std::placeholders::_1));
    direct_local_plan_sub_ = this->create_subscription<nav_msgs::msg::Path>(
      local_plan_topic_, 5,
      std::bind(&FakeVelTransform::localPlanCallback, this, std::placeholders::_1));
  } else {
    odom_sub_filter_.subscribe(this, odom_topic_);
    local_plan_sub_filter_.subscribe(this, local_plan_topic_);
    odom_sub_filter_.registerCallback(
      std::bind(&FakeVelTransform::odometryCallback, this, std::placeholders::_1));
    local_plan_sub_filter_.registerCallback(
      std::bind(&FakeVelTransform::localPlanCallback, this, std::placeholders::_1));

    // Legacy sync mode when publish_cmd_vel_on_receive is false.
    sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
      SyncPolicy(100), odom_sub_filter_, local_plan_sub_filter_);
    sync_->registerCallback(
      std::bind(&FakeVelTransform::syncCallback, this, std::placeholders::_1, std::placeholders::_2));
  }

  // 50Hz Timer heartbeat to keep `robot_base_frame -> fake_robot_base_frame` fresh & run watchdogs
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(20), std::bind(&FakeVelTransform::publishTransform, this));
}

void FakeVelTransform::cmdSpinCallback(const example_interfaces::msg::Float32::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  spin_speed_ = msg->data;
  if (!override_active_) {
    publishActiveCommandLocked();
  }
}

void FakeVelTransform::overrideActiveCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  const bool prev = override_active_;
  override_active_ = msg->data;
  last_override_time_ = this->get_clock()->now();
  if (override_active_ && !prev) {
    override_cmd_vel_ = geometry_msgs::msg::Twist();
    publishActiveCommandLocked();
  } else if (!override_active_ && prev) {
    override_cmd_vel_ = geometry_msgs::msg::Twist();
    latest_cmd_vel_.reset();
    has_recent_cmd_vel_ = false;
    publishActiveCommandLocked();
  }
}

void FakeVelTransform::overrideCmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  override_cmd_vel_ = *msg;
  last_override_time_ = this->get_clock()->now();
  if (override_active_) {
    publishActiveCommandLocked();
  }
}

void FakeVelTransform::alignWzActiveCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  const bool prev = align_wz_active_;
  align_wz_active_ = msg->data;
  last_align_wz_time_ = this->get_clock()->now();
  if (!align_wz_active_) {
    align_wz_ = 0.0f;
  }
  if (align_wz_active_ != prev) {
    publishActiveCommandLocked();
  }
}

void FakeVelTransform::alignWzCallback(const example_interfaces::msg::Float32::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  align_wz_ = msg->data;
  last_align_wz_time_ = this->get_clock()->now();
  if (align_wz_active_) {
    publishActiveCommandLocked();
  }
}

void FakeVelTransform::tunnelAlignCallback(
  const geometry_msgs::msg::Vector3::ConstSharedPtr & msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  const bool prev = tunnel_align_active_;
  const rclcpp::Time now_time = this->get_clock()->now();
  // TunnelAssistController hardware contract: msg->x = align angle (deg), msg->y = active (1/0).
  tunnel_align_active_ = (msg->y > 0.5);
  last_tunnel_align_time_ = now_time;
  if (override_active_) {
    return;
  }
  const bool block_blind_recovery = shouldBlockBlindRecoveryInTunnel(
    tunnel_align_active_,
    isControllerFreshLocked(now_time, TUNNEL_RECOVERY_CONTROLLER_TIMEOUT));
  if (block_blind_recovery && (has_recent_cmd_vel_ || !prev)) {
    latest_cmd_vel_.reset();
    has_recent_cmd_vel_ = false;
    publishActiveCommandLocked();
  } else if (tunnel_align_active_ != prev) {
    publishActiveCommandLocked();
  }
}

void FakeVelTransform::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
  double angle_snapshot = 0.0;
  rclcpp::Time odom_stamp(msg->header.stamp, this->get_clock()->get_clock_type());
  {
    std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
    has_odom_ = true;
    current_robot_base_angle_ = tf2::getYaw(msg->pose.pose.orientation);
    current_robot_base_wz_ = std::clamp(msg->twist.twist.angular.z, -15.0, 15.0);
    last_odom_stamp_ = odom_stamp;
    angle_snapshot = current_robot_base_angle_;
  }
  // Broadcast robot_base -> fake_robot_base immediately in lockstep with /odometry so TF
  // consumers querying at the exact odom stamp never suffer async wall-timer skew.
  if (odom_stamp.nanoseconds() > 0) {
    sendFakeBaseTf(angle_snapshot, odom_stamp);
  }
}

bool FakeVelTransform::isControllerFreshLocked(
  const rclcpp::Time & now_time, double timeout_sec) const
{
  if (!has_controller_activate_ || now_time.nanoseconds() == 0) {
    return false;
  }
  const double dt = (now_time - last_controller_activate_time_).seconds();
  return dt >= -0.25 && dt <= timeout_sec;
}

bool FakeVelTransform::isControllerActiveLocked(const rclcpp::Time & now_time) const
{
  return isControllerFreshLocked(now_time, CONTROLLER_TIMEOUT);
}

bool FakeVelTransform::isTunnelAlignActiveLocked(const rclcpp::Time & now_time) const
{
  if (!tunnel_align_active_ || now_time.nanoseconds() == 0 ||
      last_tunnel_align_time_.nanoseconds() == 0)
  {
    return false;
  }
  const double dt = (now_time - last_tunnel_align_time_).seconds();
  return isTunnelAlignGuardActive(tunnel_align_active_, dt, TUNNEL_ALIGN_TIMEOUT);
}

bool FakeVelTransform::isMotionCommandActiveLocked(const rclcpp::Time & now_time) const
{
  if (isControllerActiveLocked(now_time)) {
    return true;
  }
  if (!has_recent_cmd_vel_ || now_time.nanoseconds() == 0) {
    return false;
  }
  const double dt = (now_time - last_cmd_vel_time_).seconds();
  return dt >= -0.25 && dt <= CONTROLLER_TIMEOUT;
}

double FakeVelTransform::liveRobotBaseAngleLocked(double actuator_lead_sec)
{
  if (!has_odom_) {
    return current_robot_base_angle_;
  }
  double odom_age_sec = 0.0;
  if (last_odom_stamp_.nanoseconds() > 0) {
    odom_age_sec = (this->get_clock()->now() - last_odom_stamp_).seconds();
  }
  return predictSpinCompensatedYaw(
    current_robot_base_angle_, current_robot_base_wz_, odom_age_sec, actuator_lead_sec);
}

void FakeVelTransform::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  if (override_active_) {
    return;
  }
  const bool is_zero_vel = std::abs(msg->linear.x) < EPSILON && std::abs(msg->linear.y) < EPSILON &&
                           std::abs(msg->angular.z) < EPSILON;
  const rclcpp::Time now_time = this->get_clock()->now();
  const bool tunnel_align_guard = isTunnelAlignActiveLocked(now_time);
  if (!is_zero_vel &&
      shouldBlockBlindRecoveryInTunnel(
        tunnel_align_guard,
        isControllerFreshLocked(now_time, TUNNEL_RECOVERY_CONTROLLER_TIMEOUT)))
  {
    latest_cmd_vel_.reset();
    has_recent_cmd_vel_ = false;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Suppressing blind behavior_server cmd_vel (vx=%.2f vy=%.2f wz=%.2f) while tunnel_align "
      "is active and FollowPath is idle.",
      msg->linear.x, msg->linear.y, msg->angular.z);
    publishActiveCommandLocked();
    return;
  }
  // Always refresh latest_cmd_vel_ (including zero velocity) so 50 Hz alignWzCallback /
  // publishTransform never resurrect a stale non-zero velocity during stops, and track
  // last_cmd_vel_time_ so behavior_server (BackUpFreeSpace/DriveOnHeading, no local_plan)
  // stays spin-compensated in open space and is not zeroed by cmdSpinCallback.
  latest_cmd_vel_ = msg;
  has_recent_cmd_vel_ = !is_zero_vel;
  last_cmd_vel_time_ = now_time;
  const bool controller_active = isControllerActiveLocked(now_time);
  if (publish_cmd_vel_on_receive_ || is_zero_vel || align_wz_active_ || !controller_active) {
    // Publish immediately using live/phase-led yaw so full 20-30 Hz controller commands are never
    // throttled behind 10 Hz odometry sync.
    const double yaw_cmd = liveRobotBaseAngleLocked(spin_latency_lead_sec_);
    const bool use_spin = !align_wz_active_ && !tunnel_align_guard;
    auto aft_tf_vel = transformVelocity(*msg, static_cast<float>(yaw_cmd), use_spin);
    if (align_wz_active_) {
      aft_tf_vel.angular.z = align_wz_;
    }
    cmd_vel_chassis_pub_->publish(aft_tf_vel);
  }
}

void FakeVelTransform::localPlanCallback(const nav_msgs::msg::Path::ConstSharedPtr & /*msg*/)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  // Consider nav2_controller_server is activated when receiving local_plan
  has_controller_activate_ = true;
  last_controller_activate_time_ = this->get_clock()->now();
}

void FakeVelTransform::syncCallback(
  const nav_msgs::msg::Odometry::ConstSharedPtr & odom_msg,
  const nav_msgs::msg::Path::ConstSharedPtr & /*local_plan_msg*/)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  const rclcpp::Time odom_stamp(odom_msg->header.stamp, this->get_clock()->get_clock_type());
  if (!has_odom_ || last_odom_stamp_.nanoseconds() == 0 || odom_stamp >= last_odom_stamp_) {
    current_robot_base_angle_ = tf2::getYaw(odom_msg->pose.pose.orientation);
    current_robot_base_wz_ = std::clamp(odom_msg->twist.twist.angular.z, -15.0, 15.0);
    last_odom_stamp_ = odom_stamp;
  }
  has_odom_ = true;

  if (override_active_) {
    return;
  }
  if (!latest_cmd_vel_) {
    return;
  }

  const rclcpp::Time now_time = this->get_clock()->now();
  const bool use_spin = !align_wz_active_ && !isTunnelAlignActiveLocked(now_time);
  const float yaw_diff = static_cast<float>(liveRobotBaseAngleLocked(spin_latency_lead_sec_));
  geometry_msgs::msg::Twist aft_tf_vel = transformVelocity(*latest_cmd_vel_, yaw_diff, use_spin);
  if (align_wz_active_) {
    aft_tf_vel.angular.z = align_wz_;
  }

  cmd_vel_chassis_pub_->publish(aft_tf_vel);
}

void FakeVelTransform::publishActiveCommandLocked()
{
  geometry_msgs::msg::Twist base_twist;
  bool use_spin = false;
  if (override_active_) {
    base_twist = override_cmd_vel_;
    use_spin = false;
  } else {
    const rclcpp::Time now_time = this->get_clock()->now();
    const bool tunnel_align_guard = isTunnelAlignActiveLocked(now_time);
    const bool block_blind_recovery = shouldBlockBlindRecoveryInTunnel(
      tunnel_align_guard,
      isControllerFreshLocked(now_time, TUNNEL_RECOVERY_CONTROLLER_TIMEOUT));
    const bool motion_active =
      !block_blind_recovery && latest_cmd_vel_ && isMotionCommandActiveLocked(now_time);
    if (motion_active) {
      base_twist = *latest_cmd_vel_;
    }
    use_spin = !align_wz_active_ && !tunnel_align_guard;
  }

  const float yaw_cmd = static_cast<float>(liveRobotBaseAngleLocked(spin_latency_lead_sec_));
  auto aft_tf_vel = transformVelocity(base_twist, yaw_cmd, use_spin);
  if (align_wz_active_) {
    aft_tf_vel.angular.z = align_wz_;
  }
  cmd_vel_chassis_pub_->publish(aft_tf_vel);
}

void FakeVelTransform::sendFakeBaseTf(double angle_snapshot, const rclcpp::Time & stamp)
{
  if (stamp.nanoseconds() == 0) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
    if (has_last_tf_stamp_) {
      const int64_t delta_ns = stamp.nanoseconds() - last_tf_stamp_.nanoseconds();
      // Skip duplicate or slightly older timestamps when odometryCallback and timer interleave
      if (delta_ns <= 0 && delta_ns > -5'000'000'000LL) {
        return;
      }
    }
    last_tf_stamp_ = stamp;
    has_last_tf_stamp_ = true;
  }

  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = stamp;
  t.header.frame_id = robot_base_frame_;
  t.child_frame_id = fake_robot_base_frame_;
  tf2::Quaternion q;
  q.setRPY(0, 0, -angle_snapshot);
  t.transform.rotation = tf2::toMsg(q);
  tf_broadcaster_->sendTransform(t);
}

void FakeVelTransform::publishTransform()
{
  double angle_snapshot = 0.0;
  const rclcpp::Time now_time = this->get_clock()->now();
  {
    std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
    if (!has_odom_) {
      return;
    }
    // TF uses true live angle at now() (0 actuator lead) so geometry/costmaps stay unbiased.
    angle_snapshot = liveRobotBaseAngleLocked(0.0);

    if (tunnel_align_active_ && now_time.nanoseconds() > 0 &&
        last_tunnel_align_time_.nanoseconds() > 0)
    {
      const double elapsed = (now_time - last_tunnel_align_time_).seconds();
      if (elapsed > TUNNEL_ALIGN_TIMEOUT) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "tunnel_align timed out (%.2fs); releasing tunnel recovery guard safely.", elapsed);
        tunnel_align_active_ = false;
        if (!override_active_) {
          publishActiveCommandLocked();
        }
      }
    }

    const bool controller_active = isControllerActiveLocked(now_time);
    const bool motion_active = isMotionCommandActiveLocked(now_time);
    const bool tunnel_align_guard = isTunnelAlignActiveLocked(now_time);
    const bool block_blind_recovery = shouldBlockBlindRecoveryInTunnel(
      tunnel_align_guard,
      isControllerFreshLocked(now_time, TUNNEL_RECOVERY_CONTROLLER_TIMEOUT));
    if (override_active_) {
      const double elapsed =
        (now_time.nanoseconds() > 0 && last_override_time_.nanoseconds() > 0)
          ? (now_time - last_override_time_).seconds()
          : 0.0;
      if (override_timeout_sec_ > 0.0 && elapsed > override_timeout_sec_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "cmd_vel_override timed out (%.2fs); releasing override safely.", elapsed);
        override_active_ = false;
        override_cmd_vel_ = geometry_msgs::msg::Twist();
        publishActiveCommandLocked();
      } else {
        publishActiveCommandLocked();
      }
    } else if (align_wz_active_) {
      const double elapsed =
        (now_time.nanoseconds() > 0 && last_align_wz_time_.nanoseconds() > 0)
          ? (now_time - last_align_wz_time_).seconds()
          : 0.0;
      if (override_timeout_sec_ > 0.0 && elapsed > override_timeout_sec_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "cmd_align_wz timed out (%.2fs); releasing align wz safely.", elapsed);
        align_wz_active_ = false;
        align_wz_ = 0.0f;
        publishActiveCommandLocked();
      } else if (!controller_active) {
        publishActiveCommandLocked();
      }
    } else if (block_blind_recovery && has_recent_cmd_vel_) {
      latest_cmd_vel_.reset();
      has_recent_cmd_vel_ = false;
      publishActiveCommandLocked();
    } else if (
      !block_blind_recovery && latest_cmd_vel_ &&
      std::abs(current_robot_base_wz_) > 0.05 && motion_active)
    {
      // Keep gimbal-frame linear cmd_vel phase-locked at 50 Hz while gimbal_yaw spins continuously
      // (covers both FollowPath and open-field behavior_server BackUpFreeSpace/DriveOnHeading).
      publishActiveCommandLocked();
    }
  }

  sendFakeBaseTf(angle_snapshot, now_time);
}

geometry_msgs::msg::Twist FakeVelTransform::transformVelocity(
  const geometry_msgs::msg::Twist & twist, float yaw_diff, bool use_spin_speed) const
{
  const auto proj = projectTwistToChassisFrame(
    twist.linear.x, twist.linear.y, twist.angular.z, static_cast<double>(yaw_diff),
    static_cast<double>(spin_speed_), use_spin_speed);
  geometry_msgs::msg::Twist aft_tf_vel;
  aft_tf_vel.linear.x = proj.vx;
  aft_tf_vel.linear.y = proj.vy;
  aft_tf_vel.angular.z = proj.wz;
  return aft_tf_vel;
}

}  // namespace fake_vel_transform

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(fake_vel_transform::FakeVelTransform)
