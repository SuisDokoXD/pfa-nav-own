#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include "gimbal_bridge/bridge_logic.hpp"
#include "gimbal_bridge/sp_protocol.hpp"

namespace gimbal_bridge
{

class GimbalBridge : public rclcpp::Node
{
public:
  GimbalBridge()
  : Node("gimbal_bridge")
  {
    port_ = declare_parameter<std::string>("port", "/dev/ttyACM0");
    baud_ = static_cast<int>(declare_parameter<int>("baud", 115200));
    tx_rate_ = std::clamp(declare_parameter<double>("tx_rate_hz", 100.0), 1.0, 500.0);
    ros_pub_rate_ = std::max(0.0, declare_parameter<double>("ros_pub_rate_hz", 100.0));
    safety_cfg_.cmd_vel_timeout_sec = declare_parameter<double>("cmd_vel_timeout_sec", 0.5);
    safety_cfg_.tunnel_align_timeout_sec =
      declare_parameter<double>("tunnel_align_timeout_sec", 1.0);
    reconnect_interval_sec_ =
      std::max(0.1, declare_parameter<double>("reconnect_interval_sec", 1.0));
    LifterFilterConfig lifter_cfg;
    lifter_cfg.chatter_debounce_sec =
      declare_parameter<double>("lifter_chatter_debounce_sec", 0.30);
    lifter_cfg.move_pct_thresh =
      static_cast<float>(std::max(0.5, declare_parameter<double>("lifter_move_pct_thresh", 6.0)));
    lifter_cfg.settle_confirm_sec =
      std::max(0.0, declare_parameter<double>("lifter_settle_confirm_sec", 0.05));
    lifter_cfg.stationary_unfreeze_sec =
      declare_parameter<double>("lifter_stationary_unfreeze_sec", 2.0);
    lifter_filter_.setConfig(lifter_cfg);
    default_mode_ = static_cast<uint8_t>(
      std::clamp<int64_t>(declare_parameter<int>("default_mode", 0), 0, 3));
    lifter_h_min_m_ = static_cast<float>(declare_parameter<double>("lifter_h_min_m", 0.0619));
    lifter_h_max_m_ = static_cast<float>(declare_parameter<double>("lifter_h_max_m", 0.1597));
    publish_compat_lifter_joint_rad_ =
      declare_parameter<bool>("publish_compat_lifter_joint_rad", false);
    lifter_hip_q_min_rad_ =
      static_cast<float>(declare_parameter<double>("lifter_hip_q_min_rad", -1.260266));
    print_tx_ = declare_parameter<bool>("print_tx", false);
    cmd_.mode = default_mode_;

    // chassis velocity: linear.x/y -> vx/vy, angular.z -> vw
    sub_cmd_vel_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        if (
          std::isfinite(msg->linear.x) && std::isfinite(msg->linear.y) &&
          std::isfinite(msg->angular.z))
        {
          cmd_.vx = static_cast<float>(msg->linear.x);
          cmd_.vy = static_cast<float>(msg->linear.y);
          cmd_.vw = static_cast<float>(msg->angular.z);
        } else {
          cmd_.vx = 0.0F;
          cmd_.vy = 0.0F;
          cmd_.vw = 0.0F;
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Rejected non-finite /cmd_vel; zeroing chassis velocity");
        }
        last_cmd_vel_time_ = std::chrono::steady_clock::now();
        cmd_.has_cmd_vel = true;
      });

    // gimbal aim: x -> yaw, y -> pitch, z -> mode
    sub_aim_ = create_subscription<geometry_msgs::msg::Vector3>(
      "gimbal_aim", 10, [this](const geometry_msgs::msg::Vector3::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        cmd_.yaw = sanitizeFiniteFloat(msg->x, cmd_.yaw);
        cmd_.pitch = sanitizeFiniteFloat(msg->y, cmd_.pitch);
        cmd_.mode = sanitizeModeByte(msg->z, default_mode_);
      });

    // lifter target: 0 top, 1 bottom, 2 middle, 255 no change
    sub_lifter_ = create_subscription<std_msgs::msg::UInt8>(
      "lifter_cmd", 10, [this](const std_msgs::msg::UInt8::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        cmd_.lifter_cmd = msg->data;
      });

    // tunnel heading alignment: x -> target angle (deg), y -> enable
    sub_align_ = create_subscription<geometry_msgs::msg::Vector3>(
      "tunnel_align", 10, [this](const geometry_msgs::msg::Vector3::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        const bool req_active = std::isfinite(msg->y) && (msg->y != 0.0);
        if (req_active && std::isfinite(msg->x)) {
          cmd_.align_angle_deg = static_cast<float>(msg->x);
          cmd_.align_active = 1U;
        } else {
          if (req_active && !std::isfinite(msg->x)) {
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 2000,
              "Rejected non-finite /tunnel_align angle; disabling alignment");
          }
          cmd_.align_angle_deg = 0.0F;
          cmd_.align_active = 0U;
        }
        last_align_time_ = std::chrono::steady_clock::now();
        cmd_.has_align = true;
      });

    sub_enable_ = create_subscription<std_msgs::msg::Bool>(
      "auto_aim_enable", 10, [this](const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        cmd_.enable = msg->data;
      });

    pub_state_ = create_publisher<sensor_msgs::msg::Imu>("gimbal_state", 10);
    pub_rate_ = create_publisher<std_msgs::msg::Float32>("gimbal_rx_hz", 10);
    pub_connected_ = create_publisher<std_msgs::msg::Bool>(
      "gimbal_connected", rclcpp::QoS(1).transient_local());
    // [lifter_current_pos, is_transformable, transform_state_centi, tunnel_yaw_aligned]
    pub_lifter_ = create_publisher<std_msgs::msg::Int32MultiArray>("lifter_state", 10);
    // V2+fric 63 B extended feedback topics (iSAM2 kinematics + MCU link/status flags)
    pub_chassis_twist_ =
      create_publisher<geometry_msgs::msg::TwistStamped>("chassis_odom_twist", 10);
    pub_gimbal_rel_yaw_ = create_publisher<std_msgs::msg::Float32>("gimbal_rel_yaw", 10);
    pub_lifter_height_m_ = create_publisher<std_msgs::msg::Float32>("lifter_height_m", 10);
    if (publish_compat_lifter_joint_rad_) {
      pub_lifter_joint_rad_ = create_publisher<std_msgs::msg::Float32>("lifter_joint_rad", 10);
    }
    pub_mcu_flags_ = create_publisher<std_msgs::msg::UInt8>("mcu_feedback_flags", 10);

    publishConnected(false);
    RCLCPP_INFO(
      get_logger(),
      "gimbal_bridge starting on %s @ %d (tx=%.1fHz pub=%.1fHz vel_to=%.2fs align_to=%.2fs "
      "reconnect=%.2fs lifter_deb=%.2fs/%.1f%% still=%.1fs frame=%zu/%zuB)",
      port_.c_str(), baud_, tx_rate_, ros_pub_rate_, safety_cfg_.cmd_vel_timeout_sec,
      safety_cfg_.tunnel_align_timeout_sec, reconnect_interval_sec_,
      lifter_cfg.chatter_debounce_sec, lifter_cfg.move_pct_thresh,
      lifter_cfg.stationary_unfreeze_sec, sizeof(VisionToGimbal), sizeof(GimbalToVision));

    io_thread_ = std::thread(&GimbalBridge::ioLoop, this);
  }

  ~GimbalBridge() override
  {
    quit_.store(true);
    if (io_thread_.joinable()) {
      io_thread_.join();
    }
    closeSerial();
  }

private:
  bool openSerial()
  {
    closeSerial();
    const int fd = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
      return false;
    }
    termios tio{};
    if (tcgetattr(fd, &tio) != 0) {
      ::close(fd);
      return false;
    }
    cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;

    speed_t sp = B115200;
    switch (baud_) {
      case 9600: sp = B9600; break;
      case 57600: sp = B57600; break;
      case 115200: sp = B115200; break;
      case 230400: sp = B230400; break;
      case 460800: sp = B460800; break;
      case 921600: sp = B921600; break;
      default:
        RCLCPP_WARN_ONCE(get_logger(), "Unsupported baud %d, falling back to 115200", baud_);
        sp = B115200;
        break;
    }
    cfsetispeed(&tio, sp);
    cfsetospeed(&tio, sp);
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
      ::close(fd);
      return false;
    }
    tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    return true;
  }

  void closeSerial()
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  void publishConnected(bool connected)
  {
    if (!rclcpp::ok()) {
      return;
    }
    std_msgs::msg::Bool msg;
    msg.data = connected;
    pub_connected_->publish(msg);
  }

  void handleDisconnect(
    const char * reason, int err_code, std::vector<uint8_t> & acc,
    bool & has_prev_state, int & consecutive_tx_eagain)
  {
    if (err_code != 0) {
      RCLCPP_WARN(
        get_logger(), "Serial %s disconnected (%s: %s); will auto-reconnect every %.1fs",
        port_.c_str(), reason, std::strerror(err_code), reconnect_interval_sec_);
    } else {
      RCLCPP_WARN(
        get_logger(), "Serial %s disconnected (%s); will auto-reconnect every %.1fs",
        port_.c_str(), reason, reconnect_interval_sec_);
    }
    closeSerial();
    acc.clear();
    lifter_filter_.reset();
    has_prev_state = false;
    consecutive_tx_eagain = 0;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      cmd_.resetForReconnect(default_mode_);
    }
    publishConnected(false);
  }

  void ioLoop()
  {
    using Clock = std::chrono::steady_clock;
    const auto tx_period =
      std::chrono::microseconds(static_cast<int64_t>(1000000.0 / std::max(1.0, tx_rate_)));
    const auto reconnect_period =
      std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(reconnect_interval_sec_));
    const int tx_stall_limit = std::max(20, static_cast<int>(tx_rate_));
    const double min_pub_period_sec = (ros_pub_rate_ > 0.0) ? (1.0 / ros_pub_rate_) : 0.0;

    std::vector<uint8_t> acc;
    acc.reserve(4096);
    std::vector<GimbalToVision> rx_frames;
    rx_frames.reserve(32);
    uint8_t chunk[1024];

    auto last_stat = Clock::now();
    auto last_pub = Clock::time_point{};
    auto next_tx = Clock::now();
    auto next_reconnect = Clock::time_point{};
    bool ever_connected = false;
    bool has_prev_state = false;
    uint8_t prev_mode = 0U;
    uint8_t prev_lifter_pos = LIFTER_NO_CHANGE;
    uint8_t prev_transformable = 0U;
    uint8_t prev_aligned = 0U;
    uint16_t prev_status_flags = 0U;
    int frames_since = 0;
    int logged_tx = 0;
    int consecutive_tx_eagain = 0;

    while (!quit_.load()) {
      const auto loop_now = Clock::now();

      // 1. Ensure serial link is open (auto-connect at startup and auto-reconnect on drop).
      if (fd_ < 0) {
        if (loop_now >= next_reconnect) {
          if (openSerial()) {
            {
              std::lock_guard<std::mutex> lk(mtx_);
              cmd_.resetForReconnect(default_mode_);
            }
            acc.clear();
            has_prev_state = false;
            consecutive_tx_eagain = 0;
            next_tx = Clock::now();
            publishConnected(true);
            RCLCPP_INFO(
              get_logger(), "%s %s @ %d (frame %zu/%zu bytes)",
              ever_connected ? "Reconnected" : "Opened",
              port_.c_str(), baud_, sizeof(VisionToGimbal), sizeof(GimbalToVision));
            ever_connected = true;
          } else {
            const int open_err = errno;
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 3000,
              "Waiting for serial %s @ %d (%s); retrying every %.1fs",
              port_.c_str(), baud_, std::strerror(open_err), reconnect_interval_sec_);
            next_reconnect = loop_now + reconnect_period;
          }
        }

        // Still publish 0 Hz RX stat while disconnected so health monitors detect link loss.
        const double stat_dt = std::chrono::duration<double>(loop_now - last_stat).count();
        if (stat_dt >= 1.0 && rclcpp::ok()) {
          std_msgs::msg::Float32 m;
          m.data = 0.0F;
          pub_rate_->publish(m);
          frames_since = 0;
          last_stat = loop_now;
        }
        if (fd_ < 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
          continue;
        }
      }

      // 2. Event-driven wait on serial RX up to the next TX deadline (capped at 20 ms for fast exit).
      int wait_ms = 1;
      const auto now_before_poll = Clock::now();
      if (next_tx > now_before_poll) {
        const auto rem_ms =
          std::chrono::duration_cast<std::chrono::milliseconds>(next_tx - now_before_poll).count();
        wait_ms = static_cast<int>(std::clamp<int64_t>(rem_ms, 1, 20));
      } else {
        wait_ms = 0;
      }

      pollfd pfd{};
      pfd.fd = fd_;
      pfd.events = POLLIN;
      const int pret = ::poll(&pfd, 1, wait_ms);
      if (pret < 0) {
        if (errno != EINTR) {
          handleDisconnect("poll failed", errno, acc, has_prev_state, consecutive_tx_eagain);
          next_reconnect = Clock::now() + reconnect_period;
          continue;
        }
      } else if (pret > 0) {
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
          handleDisconnect("USB hangup/error", 0, acc, has_prev_state, consecutive_tx_eagain);
          next_reconnect = Clock::now() + reconnect_period;
          continue;
        }
        if ((pfd.revents & POLLIN) != 0) {
          bool disconnected = false;
          for (int r = 0; r < 16; ++r) {
            const ssize_t n = ::read(fd_, chunk, sizeof(chunk));
            if (n > 0) {
              acc.insert(acc.end(), chunk, chunk + n);
            } else if (n == 0) {
              if (r == 0) {
                handleDisconnect("EOF (device detached)", 0, acc, has_prev_state, consecutive_tx_eagain);
                next_reconnect = Clock::now() + reconnect_period;
                disconnected = true;
              }
              break;
            } else {
              if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                break;
              }
              handleDisconnect("read error", errno, acc, has_prev_state, consecutive_tx_eagain);
              next_reconnect = Clock::now() + reconnect_period;
              disconnected = true;
              break;
            }
          }
          if (disconnected) {
            continue;
          }

          rx_frames.clear();
          const std::size_t parsed = extractValidRxFrames(acc, rx_frames);
          if (parsed > 0U) {
            frames_since += static_cast<int>(parsed);
            const auto rx_now = Clock::now();
            const double rx_sec = std::chrono::duration<double>(rx_now.time_since_epoch()).count();
            for (std::size_t idx = 0; idx < rx_frames.size(); ++idx) {
              const auto & frame = rx_frames[idx];
              const bool is_newest = (idx + 1U == rx_frames.size());
              const float height_m = frame.lifterHeightMeters();
              const float transform_pct =
                computeLifterPercent(height_m, lifter_h_min_m_, lifter_h_max_m_);
              const uint8_t raw_mode = frame.gimbalMode();
              const uint8_t raw_pos = frame.lifterCurrentPos();
              const uint8_t raw_aligned = frame.tunnelYawAligned() ? 1U : 0U;
              const uint8_t filtered_xfm = lifter_filter_.update(
                rx_sec, raw_pos, frame.isTransformable(), transform_pct) ? 1U : 0U;
              const bool state_edge = !has_prev_state ||
                raw_mode != prev_mode ||
                raw_pos != prev_lifter_pos ||
                filtered_xfm != prev_transformable ||
                raw_aligned != prev_aligned ||
                frame.status_flags != prev_status_flags;
              const double since_pub = has_prev_state
                ? std::chrono::duration<double>(rx_now - last_pub).count()
                : 1e9;
              if (state_edge || (is_newest && since_pub >= min_pub_period_sec)) {
                publishState(frame, filtered_xfm, transform_pct);
                last_pub = rx_now;
                has_prev_state = true;
                prev_mode = raw_mode;
                prev_lifter_pos = raw_pos;
                prev_transformable = filtered_xfm;
                prev_aligned = raw_aligned;
                prev_status_flags = frame.status_flags;
              }
            }
          }
        }
      }

      // 3. Scheduled TX at tx_rate_ Hz with cmd_vel + tunnel_align timeouts and NaN guards.
      const auto tx_now = Clock::now();
      if (fd_ >= 0 && tx_now >= next_tx) {
        next_tx += tx_period;
        if (next_tx < tx_now - tx_period) {
          next_tx = tx_now + tx_period;
        }

        BridgeCommandState snap;
        {
          std::lock_guard<std::mutex> lk(mtx_);
          snap = cmd_;
          if (cmd_.has_cmd_vel) {
            snap.cmd_vel_age_sec =
              std::chrono::duration<double>(tx_now - last_cmd_vel_time_).count();
          }
          if (cmd_.has_align) {
            snap.align_age_sec =
              std::chrono::duration<double>(tx_now - last_align_time_).count();
          }
        }

        const VisionToGimbal tx = buildSafeTxFrame(snap, safety_cfg_, tx_seq_++);
        const auto * raw_tx = reinterpret_cast<const uint8_t *>(&tx);
        std::size_t written = 0U;
        int partial_retries = 0;
        bool tx_disconnected = false;
        while (written < sizeof(tx)) {
          const ssize_t w = ::write(fd_, raw_tx + written, sizeof(tx) - written);
          if (w > 0) {
            written += static_cast<std::size_t>(w);
            continue;
          }
          if (w < 0) {
            const int werr = errno;
            if (werr == EINTR) {
              continue;
            }
            if (werr == EAGAIN || werr == EWOULDBLOCK) {
              if (written == 0U) {
                if (++consecutive_tx_eagain >= tx_stall_limit) {
                  handleDisconnect(
                    "TX stalled (EAGAIN)", werr, acc, has_prev_state, consecutive_tx_eagain);
                  next_reconnect = Clock::now() + reconnect_period;
                  tx_disconnected = true;
                }
                break;
              }
              if (partial_retries < 3) {
                ++partial_retries;
                struct pollfd tx_pfd{};
                tx_pfd.fd = fd_;
                tx_pfd.events = POLLOUT;
                if (::poll(&tx_pfd, 1, 5) > 0) {
                  continue;
                }
              }
              handleDisconnect(
                "TX short write stall", werr, acc, has_prev_state, consecutive_tx_eagain);
              next_reconnect = Clock::now() + reconnect_period;
              tx_disconnected = true;
              break;
            }
            handleDisconnect("write error", werr, acc, has_prev_state, consecutive_tx_eagain);
            next_reconnect = Clock::now() + reconnect_period;
            tx_disconnected = true;
            break;
          }
          handleDisconnect(
            "TX short write returned 0", EIO, acc, has_prev_state, consecutive_tx_eagain);
          next_reconnect = Clock::now() + reconnect_period;
          tx_disconnected = true;
          break;
        }
        if (tx_disconnected) {
          continue;
        }
        if (written == sizeof(tx)) {
          consecutive_tx_eagain = 0;
          if (print_tx_ && logged_tx < 5) {
            RCLCPP_INFO(
              get_logger(),
              "tx seq=%u mode=%u yaw=%.3f pitch=%.3f vx=%.3f vy=%.3f vw=%.3f "
              "lifter_wire=%u align=%u/%.2fdeg crc=0x%04X",
              tx.cmd_seq, tx.mode(), tx.yaw, tx.pitch, tx.vx, tx.vy, tx.vw,
              tx.lifterWirePos(), tx.tunnelAlignActive() ? 1U : 0U,
              tx.tunnelAlignAngleDeg(), tx.crc16);
            ++logged_tx;
          }
        }
      }

      // 4. 1 Hz RX rate report.
      const auto stat_now = Clock::now();
      const double stat_dt = std::chrono::duration<double>(stat_now - last_stat).count();
      if (stat_dt >= 1.0 && rclcpp::ok()) {
        std_msgs::msg::Float32 m;
        m.data = static_cast<float>(frames_since / stat_dt);
        pub_rate_->publish(m);
        frames_since = 0;
        last_stat = stat_now;
      }
    }

    // Leave a real C board in a safe stopped state (zero velocity, align off, lifter untouched).
    if (fd_ >= 0) {
      const VisionToGimbal stop_tx = buildSafeStopFrame(tx_seq_++);
      if (::write(fd_, &stop_tx, sizeof(stop_tx)) < 0) {
        // best effort on shutdown
      }
      closeSerial();
    }
  }

  void publishState(
    const GimbalToVision & f, uint8_t filtered_transformable, float transform_pct)
  {
    if (!rclcpp::ok()) {
      return;
    }
    const auto stamp = now();
    const QuatWXYZ q = reconstructGimbalQuat(f.yaw, f.pitch);

    sensor_msgs::msg::Imu imu;
    imu.header.stamp = stamp;
    imu.header.frame_id = "gimbal";
    imu.orientation.w = q.w;
    imu.orientation.x = q.x;
    imu.orientation.y = q.y;
    imu.orientation.z = q.z;
    imu.angular_velocity.x = f.yaw_vel;
    imu.angular_velocity.y = f.pitch_vel;
    imu.angular_velocity.z = static_cast<double>(f.gimbalMode());
    pub_state_->publish(imu);

    std_msgs::msg::Int32MultiArray lift;
    lift.data.resize(4);
    lift.data[0] = static_cast<int32_t>(f.lifterCurrentPos());
    lift.data[1] = static_cast<int32_t>(filtered_transformable);
    lift.data[2] = sanitizeTransformStateCenti(transform_pct);
    lift.data[3] = f.tunnelYawAligned() ? 1 : 0;
    pub_lifter_->publish(lift);

    geometry_msgs::msg::TwistStamped tw;
    tw.header.stamp = stamp;
    tw.header.frame_id = "base_footprint";
    tw.twist.linear.x = f.chassisVxMps();
    tw.twist.linear.y = f.chassisVyMps();
    tw.twist.angular.z = 0.0;
    pub_chassis_twist_->publish(tw);

    std_msgs::msg::Float32 rel_yaw;
    rel_yaw.data = f.gimbal_rel_yaw_rad;
    pub_gimbal_rel_yaw_->publish(rel_yaw);

    std_msgs::msg::Float32 height_msg;
    height_msg.data = f.lifterHeightMeters();
    pub_lifter_height_m_->publish(height_msg);

    if (publish_compat_lifter_joint_rad_ && pub_lifter_joint_rad_) {
      std_msgs::msg::Float32 hip_rad;
      hip_rad.data = (transform_pct * 0.01F) * lifter_hip_q_min_rad_;
      pub_lifter_joint_rad_->publish(hip_rad);
    }

    std_msgs::msg::UInt8 mcu_flags;
    mcu_flags.data = f.lowFlags();
    pub_mcu_flags_->publish(mcu_flags);
  }

  std::string port_;
  int baud_ = 115200;
  double tx_rate_ = 100.0;
  double ros_pub_rate_ = 100.0;
  double reconnect_interval_sec_ = 1.0;
  TxSafetyConfig safety_cfg_{};
  LifterTransformableFilter lifter_filter_{};
  uint8_t default_mode_ = 0U;
  float lifter_h_min_m_ = 0.0619F;
  float lifter_h_max_m_ = 0.1597F;
  bool publish_compat_lifter_joint_rad_ = false;
  float lifter_hip_q_min_rad_ = -1.260266F;
  bool print_tx_ = false;
  int fd_ = -1;
  uint8_t tx_seq_ = 0U;
  std::atomic<bool> quit_{false};
  std::thread io_thread_;

  std::mutex mtx_;
  BridgeCommandState cmd_{};
  std::chrono::steady_clock::time_point last_cmd_vel_time_{};
  std::chrono::steady_clock::time_point last_align_time_{};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr sub_aim_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr sub_align_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_lifter_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_enable_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_state_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_rate_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_connected_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr pub_lifter_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_chassis_twist_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_gimbal_rel_yaw_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_lifter_height_m_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_lifter_joint_rad_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr pub_mcu_flags_;
};

}  // namespace gimbal_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<gimbal_bridge::GimbalBridge>());
  rclcpp::shutdown();
  return 0;
}
