
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
enum class GuardState
{
  PASS,
  EMERGENCY_STOP,
  SCAN_TIMEOUT,
  CMD_TIMEOUT
};

const char * state_to_string(GuardState state)
{
  switch (state) {
    case GuardState::PASS:
      return "PASS";
    case GuardState::EMERGENCY_STOP:
      return "EMERGENCY_STOP";
    case GuardState::SCAN_TIMEOUT:
      return "SCAN_TIMEOUT";
    case GuardState::CMD_TIMEOUT:
      return "CMD_TIMEOUT";
  }
  return "UNKNOWN";
}
}  // namespace

class SafetyGuardNode : public rclcpp::Node
{
public:
  SafetyGuardNode()
  : Node("amr_safety_guard"),
    last_scan_recv_time_(0, 0, this->get_clock()->get_clock_type()),
    last_cmd_recv_time_(0, 0, this->get_clock()->get_clock_type()),
    prev_scan_stamp_(0, 0, this->get_clock()->get_clock_type()),
    estop_enter_time_(0, 0, this->get_clock()->get_clock_type())
  {
    // 可配置话题名：Step 1 接 /cmd_vel_raw，Step 3 接入 BT 后零改码切到 /cmd_vel_bt
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/scan");
    cmd_in_topic_ = this->declare_parameter<std::string>("cmd_in_topic", "/cmd_vel_raw");
    cmd_out_topic_ = this->declare_parameter<std::string>("cmd_out_topic", "/cmd_vel");

    // 几何参数：对齐 delivery_amr (0.50m x 0.42m) 与 laser_joint (x=0.18, y=0.0, yaw=0.0)
    robot_front_x_ = this->declare_parameter<double>("robot_front_x", 0.25);
    corridor_half_width_ = this->declare_parameter<double>("corridor_half_width", 0.26);
    laser_x_offset_ = this->declare_parameter<double>("laser_x_offset", 0.18);
    laser_y_offset_ = this->declare_parameter<double>("laser_y_offset", 0.0);
    laser_yaw_offset_ = this->declare_parameter<double>("laser_yaw_offset", 0.0);
    min_valid_range_ = this->declare_parameter<double>("min_valid_range", 0.22);
    max_check_dist_ = this->declare_parameter<double>("max_check_dist", 3.0);
    min_cluster_points_ = std::max<int64_t>(
      1, this->declare_parameter<int64_t>("min_cluster_points", 2));

    // 硬 AEB 阈值（stop_dist 必须大于盲区 0.18 + 0.22 - 0.25 = 0.15m）
    stop_dist_ = this->declare_parameter<double>("stop_dist", 0.25);
    ittc_stop_sec_ = this->declare_parameter<double>("ittc_stop_sec", 0.8);
    release_dist_margin_ = this->declare_parameter<double>("release_dist_margin", 0.12);
    release_ittc_margin_ = this->declare_parameter<double>("release_ittc_margin", 0.4);
    estop_hold_sec_ = this->declare_parameter<double>("estop_hold_sec", 0.5);

    // 相对逼近速度低通滤波（抗雷达测距抖动与障碍突现尖峰）
    v_rel_alpha_ = std::clamp(this->declare_parameter<double>("v_rel_alpha", 0.35), 0.05, 1.0);
    jump_reset_dist_ = this->declare_parameter<double>("jump_reset_dist", 0.60);

    // 频率与看门狗
    const double control_freq_hz = std::max(
      1.0, this->declare_parameter<double>("control_freq_hz", 25.0));
    scan_timeout_sec_ = this->declare_parameter<double>("scan_timeout_sec", 0.5);
    cmd_timeout_sec_ = this->declare_parameter<double>("cmd_timeout_sec", 0.5);

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_,
      rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        this->on_scan(msg);
      });

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      cmd_in_topic_,
      10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        latest_cmd_ = *msg;
        last_cmd_recv_time_ = this->now();
        has_cmd_ = true;
      });

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_out_topic_, 10);
    clearance_pub_ =
      this->create_publisher<std_msgs::msg::Float32>("/safety_guard/min_clearance", 10);
    ittc_pub_ = this->create_publisher<std_msgs::msg::Float32>("/safety_guard/min_ittc", 10);
    vrel_pub_ =
      this->create_publisher<std_msgs::msg::Float32>("/safety_guard/rel_approach_vel", 10);
    state_pub_ = this->create_publisher<std_msgs::msg::String>("/safety_guard/state", 10);
    estop_pub_ = this->create_publisher<std_msgs::msg::Bool>("/safety_guard/estop_active", 10);

    const auto period = std::chrono::duration<double>(1.0 / control_freq_hz);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      [this]() { this->control_loop(); });

    const double blind_zone = std::max(0.0, laser_x_offset_ + min_valid_range_ - robot_front_x_);
    RCLCPP_INFO(
      this->get_logger(),
      "Hard AEB Guard ready: %s -> %s (scan=%s, freq=%.1fHz, laser=[%.2f, %.2f, %.2frad], "
      "blind_zone=%.2fm, stop=%.2fm/%.2fs)",
      cmd_in_topic_.c_str(), cmd_out_topic_.c_str(), scan_topic_.c_str(),
      control_freq_hz, laser_x_offset_, laser_y_offset_, laser_yaw_offset_,
      blind_zone, stop_dist_, ittc_stop_sec_);
  }

private:
  double compute_min_front_clearance(const sensor_msgs::msg::LaserScan & scan) const
  {
    const std::size_t n = scan.ranges.size();
    const double r_min = std::max(static_cast<double>(scan.range_min), min_valid_range_);
    const double r_max = static_cast<double>(scan.range_max);

    std::vector<double> clearances;
    clearances.reserve(64);

    for (std::size_t i = 0; i < n; ++i) {
      const float r_raw = scan.ranges[i];
      if (!std::isfinite(r_raw)) {
        continue;
      }
      const double r = static_cast<double>(r_raw);
      if (r < r_min || r > r_max) {
        continue;
      }

      const double angle =
        static_cast<double>(scan.angle_min) +
        static_cast<double>(i) * static_cast<double>(scan.angle_increment) +
        laser_yaw_offset_;

      // 仅检查雷达前向半球
      if (std::cos(angle) <= 0.0) {
        continue;
      }

      const double x_base = laser_x_offset_ + r * std::cos(angle);
      const double y_base = laser_y_offset_ + r * std::sin(angle);

      if (x_base <= 0.05 || std::abs(y_base) > corridor_half_width_) {
        continue;
      }

      const double clearance = std::max(0.0, x_base - robot_front_x_);
      if (clearance <= max_check_dist_) {
        clearances.push_back(clearance);
      }
    }

    const auto k_count = static_cast<std::size_t>(min_cluster_points_);
    if (clearances.size() < k_count) {
      return kClearanceInf;
    }

    const std::size_t kth_idx = k_count - 1;
    std::nth_element(
      clearances.begin(),
      clearances.begin() + static_cast<std::ptrdiff_t>(kth_idx),
      clearances.end());
    return clearances[kth_idx];
  }

  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    const double clearance = compute_min_front_clearance(*msg);
    const rclcpp::Time stamp(msg->header.stamp, this->get_clock()->get_clock_type());

    if (!has_prev_scan_stamp_) {
      prev_scan_stamp_ = stamp;
      prev_clearance_ = clearance;
      filtered_v_rel_ = 0.0;
      has_prev_scan_stamp_ = true;
    } else {
      const double dt = (stamp - prev_scan_stamp_).seconds();
      if (dt < 0.0 || dt > 0.5) {
        // 仿真时钟重置或帧间隔过大，重置差分速度
        filtered_v_rel_ = 0.0;
        prev_scan_stamp_ = stamp;
        prev_clearance_ = clearance;
      } else if (dt > 0.01) {
        if (std::isfinite(clearance) && std::isfinite(prev_clearance_)) {
          const double delta = clearance - prev_clearance_;
          if (std::abs(delta) > jump_reset_dist_) {
            // 障碍突现或移出走廊时不制造伪速度尖峰
            filtered_v_rel_ = 0.0;
          } else {
            const double raw_v_rel = std::clamp(-delta / dt, -3.0, 3.0);
            filtered_v_rel_ =
              v_rel_alpha_ * raw_v_rel + (1.0 - v_rel_alpha_) * filtered_v_rel_;
          }
        } else {
          filtered_v_rel_ = 0.0;
        }
        prev_scan_stamp_ = stamp;
        prev_clearance_ = clearance;
      }
    }

    latest_clearance_ = clearance;
    last_scan_recv_time_ = this->now();
    has_scan_ = true;
  }

  double safe_elapsed_sec(const rclcpp::Time & now, rclcpp::Time & ref) const
  {
    const double dt = (now - ref).seconds();
    if (dt < 0.0) {
      ref = now;
      return 0.0;
    }
    return dt;
  }

  void publish_diagnostics(
    GuardState state, double min_clearance, double min_ittc, bool estop_active)
  {
    std_msgs::msg::Float32 clear_msg;
    clear_msg.data = static_cast<float>(std::clamp(min_clearance, 0.0, kMaxReportVal));
    clearance_pub_->publish(clear_msg);

    std_msgs::msg::Float32 ittc_msg;
    ittc_msg.data = static_cast<float>(std::clamp(min_ittc, 0.0, kMaxReportVal));
    ittc_pub_->publish(ittc_msg);

    std_msgs::msg::Float32 vrel_msg;
    vrel_msg.data = static_cast<float>(filtered_v_rel_);
    vrel_pub_->publish(vrel_msg);

    std_msgs::msg::String state_msg;
    state_msg.data = state_to_string(state);
    state_pub_->publish(state_msg);

    std_msgs::msg::Bool estop_msg;
    estop_msg.data = estop_active;
    estop_pub_->publish(estop_msg);

    if (state != prev_state_) {
      if (state == GuardState::EMERGENCY_STOP || state == GuardState::SCAN_TIMEOUT) {
        RCLCPP_WARN(
          this->get_logger(),
          "AEB state: %s -> %s (clearance=%.2fm, v_rel=%.2fm/s, iTTC=%.2fs)",
          state_to_string(prev_state_), state_to_string(state),
          std::min(min_clearance, kMaxReportVal), filtered_v_rel_,
          std::min(min_ittc, kMaxReportVal));
      } else {
        RCLCPP_INFO(
          this->get_logger(),
          "AEB state: %s -> %s (clearance=%.2fm, v_rel=%.2fm/s, iTTC=%.2fs)",
          state_to_string(prev_state_), state_to_string(state),
          std::min(min_clearance, kMaxReportVal), filtered_v_rel_,
          std::min(min_ittc, kMaxReportVal));
      }
      prev_state_ = state;
    }
  }

  void control_loop()
  {
    const rclcpp::Time now = this->now();
    geometry_msgs::msg::Twist zero_cmd;

    // 1. 雷达断链看门狗：fail-safe 硬制动
    if (!has_scan_ || safe_elapsed_sec(now, last_scan_recv_time_) > scan_timeout_sec_) {
      in_estop_ = false;
      cmd_pub_->publish(zero_cmd);
      publish_diagnostics(GuardState::SCAN_TIMEOUT, kClearanceInf, kMaxReportVal, true);
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "No fresh %s received -> holding zero velocity (SCAN_TIMEOUT).", scan_topic_.c_str());
      return;
    }

    const double min_clearance = latest_clearance_;

    // 2. 控制指令看门狗：上游断开或未启动时清零输出
    if (!has_cmd_ || safe_elapsed_sec(now, last_cmd_recv_time_) > cmd_timeout_sec_) {
      in_estop_ = false;
      cmd_pub_->publish(zero_cmd);
      publish_diagnostics(GuardState::CMD_TIMEOUT, min_clearance, kMaxReportVal, false);
      return;
    }

    const double vx_in = latest_cmd_.linear.x;

    // 3. 静止、纯原地转向或倒车时放行（防止被挡住后无法掉头脱离）
    if (vx_in <= 0.01) {
      in_estop_ = false;
      cmd_pub_->publish(latest_cmd_);
      publish_diagnostics(GuardState::PASS, min_clearance, kMaxReportVal, false);
      return;
    }

    // 4. 取“指令前进速度”与“雷达差分逼近速度”中的较大值：
    //    既避免急停后 v_rel->0 导致解锁抖动，又能提前拦住迎面快速逼近的动态障碍
    const double v_closing = std::max(vx_in, filtered_v_rel_);
    double min_ittc = kMaxReportVal;
    if (std::isfinite(min_clearance)) {
      min_ittc = (min_clearance <= 0.0) ? 0.0 : std::min(min_clearance / v_closing, kMaxReportVal);
    }

    const bool estop_trigger = (min_clearance <= stop_dist_) || (min_ittc <= ittc_stop_sec_);
    const bool estop_clear =
      (min_clearance >= stop_dist_ + release_dist_margin_) &&
      (min_ittc >= ittc_stop_sec_ + release_ittc_margin_);

    if (in_estop_) {
      const double held_sec = safe_elapsed_sec(now, estop_enter_time_);
      if (estop_clear && held_sec >= estop_hold_sec_) {
        in_estop_ = false;
      }
    } else if (estop_trigger) {
      in_estop_ = true;
      estop_enter_time_ = now;
    }

    if (in_estop_) {
      cmd_pub_->publish(zero_cmd);
      publish_diagnostics(GuardState::EMERGENCY_STOP, min_clearance, min_ittc, true);
    } else {
      cmd_pub_->publish(latest_cmd_);
      publish_diagnostics(GuardState::PASS, min_clearance, min_ittc, false);
    }
  }

  static constexpr double kClearanceInf = std::numeric_limits<double>::infinity();
  static constexpr double kMaxReportVal = 99.0;

  std::string scan_topic_;
  std::string cmd_in_topic_;
  std::string cmd_out_topic_;

  double robot_front_x_{0.25};
  double corridor_half_width_{0.26};
  double laser_x_offset_{0.18};
  double laser_y_offset_{0.0};
  double laser_yaw_offset_{0.0};
  double min_valid_range_{0.22};
  double max_check_dist_{3.0};
  int64_t min_cluster_points_{2};

  double stop_dist_{0.25};
  double ittc_stop_sec_{0.8};
  double release_dist_margin_{0.12};
  double release_ittc_margin_{0.4};
  double estop_hold_sec_{0.5};

  double v_rel_alpha_{0.35};
  double jump_reset_dist_{0.60};

  double scan_timeout_sec_{0.5};
  double cmd_timeout_sec_{0.5};

  rclcpp::Time last_scan_recv_time_;
  rclcpp::Time last_cmd_recv_time_;
  rclcpp::Time prev_scan_stamp_;
  rclcpp::Time estop_enter_time_;

  bool has_scan_{false};
  bool has_cmd_{false};
  bool has_prev_scan_stamp_{false};
  bool in_estop_{false};
  double latest_clearance_{kClearanceInf};
  double prev_clearance_{kClearanceInf};
  double filtered_v_rel_{0.0};
  GuardState prev_state_{GuardState::PASS};

  geometry_msgs::msg::Twist latest_cmd_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr clearance_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ittc_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr vrel_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyGuardNode>());
  rclcpp::shutdown();
  return 0;
}
