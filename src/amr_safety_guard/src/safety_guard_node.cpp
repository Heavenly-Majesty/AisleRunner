#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "amr_safety_guard/latency_tracker.hpp"
#include "amr_safety_guard/safety_guard_core.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

using amr_safety_guard::GuardConfig;
using amr_safety_guard::GuardDecision;
using amr_safety_guard::GuardState;
using amr_safety_guard::LatencyStats;
using amr_safety_guard::LatencyTracker;
using amr_safety_guard::SafetyGuardCore;
using amr_safety_guard::ScanView;
using amr_safety_guard::state_to_string;

class SafetyGuardNode : public rclcpp::Node
{
public:
  SafetyGuardNode()
  : Node("amr_safety_guard")
  {
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/scan");
    cmd_in_topic_ = this->declare_parameter<std::string>("cmd_in_topic", "/cmd_vel_raw");
    cmd_out_topic_ = this->declare_parameter<std::string>("cmd_out_topic", "/cmd_vel");
    // Relative prefix keeps root-namespace topics at /safety_guard/* while staying namespace-safe.
    diag_prefix_ = this->declare_parameter<std::string>("diag_prefix", "safety_guard");
    while (diag_prefix_.size() > 1 && diag_prefix_.back() == '/') {
      diag_prefix_.pop_back();
    }
    if (scan_topic_.empty() || cmd_in_topic_.empty() || cmd_out_topic_.empty()) {
      throw std::invalid_argument("scan_topic, cmd_in_topic, and cmd_out_topic must be non-empty.");
    }
    if (diag_prefix_.empty() || diag_prefix_ == "/") {
      throw std::invalid_argument("diag_prefix must be a non-empty topic prefix.");
    }

    GuardConfig cfg;
    cfg.robot_front_x = this->declare_parameter<double>("robot_front_x", cfg.robot_front_x);
    cfg.corridor_half_width =
      this->declare_parameter<double>("corridor_half_width", cfg.corridor_half_width);
    cfg.laser_x_offset = this->declare_parameter<double>("laser_x_offset", cfg.laser_x_offset);
    cfg.laser_y_offset = this->declare_parameter<double>("laser_y_offset", cfg.laser_y_offset);
    cfg.laser_yaw_offset = this->declare_parameter<double>("laser_yaw_offset", cfg.laser_yaw_offset);
    cfg.min_valid_range = this->declare_parameter<double>("min_valid_range", cfg.min_valid_range);
    cfg.max_check_dist = this->declare_parameter<double>("max_check_dist", cfg.max_check_dist);

    const int64_t min_cluster_raw =
      this->declare_parameter<int64_t>("min_cluster_points", static_cast<int64_t>(cfg.min_cluster_points));
    if (min_cluster_raw < 1) {
      throw std::invalid_argument("min_cluster_points must be >= 1.");
    }
    cfg.min_cluster_points = static_cast<std::size_t>(min_cluster_raw);

    cfg.stop_dist = this->declare_parameter<double>("stop_dist", cfg.stop_dist);
    cfg.ittc_stop_sec = this->declare_parameter<double>("ittc_stop_sec", cfg.ittc_stop_sec);
    cfg.release_dist_margin =
      this->declare_parameter<double>("release_dist_margin", cfg.release_dist_margin);
    cfg.release_ittc_margin =
      this->declare_parameter<double>("release_ittc_margin", cfg.release_ittc_margin);
    cfg.estop_hold_sec = this->declare_parameter<double>("estop_hold_sec", cfg.estop_hold_sec);
    cfg.v_rel_alpha = this->declare_parameter<double>("v_rel_alpha", cfg.v_rel_alpha);
    cfg.jump_reset_dist = this->declare_parameter<double>("jump_reset_dist", cfg.jump_reset_dist);
    cfg.v_rel_clamp_mps = this->declare_parameter<double>("v_rel_clamp_mps", cfg.v_rel_clamp_mps);
    cfg.scan_timeout_sec = this->declare_parameter<double>("scan_timeout_sec", cfg.scan_timeout_sec);
    cfg.cmd_timeout_sec = this->declare_parameter<double>("cmd_timeout_sec", cfg.cmd_timeout_sec);

    const double control_freq_hz = this->declare_parameter<double>("control_freq_hz", 25.0);
    if (!std::isfinite(control_freq_hz) || control_freq_hz <= 0.0) {
      throw std::invalid_argument("control_freq_hz must be finite and > 0.");
    }

    const int64_t cmd_qos_depth_raw = this->declare_parameter<int64_t>("cmd_qos_depth", 1);
    if (cmd_qos_depth_raw < 1 || cmd_qos_depth_raw > 100) {
      throw std::invalid_argument("cmd_qos_depth must be in [1, 100].");
    }
    const auto cmd_qos =
      rclcpp::QoS(rclcpp::KeepLast(static_cast<std::size_t>(cmd_qos_depth_raw)))
      .reliable()
      .durability_volatile();

    perf_log_interval_sec_ = this->declare_parameter<double>("perf_log_interval_sec", 5.0);
    if (!std::isfinite(perf_log_interval_sec_) || perf_log_interval_sec_ < 0.0) {
      throw std::invalid_argument("perf_log_interval_sec must be finite and >= 0.");
    }
    const int64_t perf_window_raw = this->declare_parameter<int64_t>("perf_window_size", 500);
    if (perf_window_raw < 10 || perf_window_raw > 10000) {
      throw std::invalid_argument("perf_window_size must be in [10, 10000].");
    }
    const auto perf_window = static_cast<std::size_t>(perf_window_raw);

    // Fail-fast parameter validation inside SafetyGuardCore constructor.
    core_ = std::make_unique<SafetyGuardCore>(cfg);
    scan_cb_tracker_ = LatencyTracker(perf_window);
    scan_period_tracker_ = LatencyTracker(perf_window);
    loop_cb_tracker_ = LatencyTracker(perf_window);
    last_perf_log_steady_ = std::chrono::steady_clock::now();

    const auto diag_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_out_topic_, cmd_qos);
    clearance_pub_ =
      this->create_publisher<std_msgs::msg::Float32>(diag_prefix_ + "/min_clearance", diag_qos);
    ittc_pub_ =
      this->create_publisher<std_msgs::msg::Float32>(diag_prefix_ + "/min_ittc", diag_qos);
    vrel_pub_ =
      this->create_publisher<std_msgs::msg::Float32>(diag_prefix_ + "/rel_approach_vel", diag_qos);
    state_pub_ = this->create_publisher<std_msgs::msg::String>(diag_prefix_ + "/state", diag_qos);
    estop_pub_ =
      this->create_publisher<std_msgs::msg::Bool>(diag_prefix_ + "/estop_active", diag_qos);

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_,
      rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        this->on_scan(msg);
      });

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      cmd_in_topic_,
      cmd_qos,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        this->on_cmd(msg);
      });

    const auto period = std::chrono::duration<double>(1.0 / control_freq_hz);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      [this]() { this->control_loop(); });

    RCLCPP_INFO(
      this->get_logger(),
      "Hard AEB Guard ready: %s -> %s (scan=%s, diag=%s/*, freq=%.1fHz, cmd_depth=%lld, "
      "blind_zone=%.2fm, stop=%.2fm/%.2fs)",
      cmd_in_topic_.c_str(), cmd_out_topic_.c_str(), scan_topic_.c_str(), diag_prefix_.c_str(),
      control_freq_hz, static_cast<long long>(cmd_qos_depth_raw),
      core_->config().blind_zone_m(), core_->config().stop_dist, core_->config().ittc_stop_sec);
  }

private:
  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    const auto t_start = std::chrono::steady_clock::now();
    if (has_prev_scan_steady_) {
      const double dt_us =
        std::chrono::duration<double, std::micro>(t_start - prev_scan_steady_).count();
      scan_period_tracker_.record(dt_us);
    }
    prev_scan_steady_ = t_start;
    has_prev_scan_steady_ = true;

    const rclcpp::Time stamp(msg->header.stamp, this->get_clock()->get_clock_type());
    const ScanView view{
      msg->ranges.data(),
      msg->ranges.size(),
      static_cast<double>(msg->angle_min),
      static_cast<double>(msg->angle_increment),
      static_cast<double>(msg->range_min),
      static_cast<double>(msg->range_max),
      stamp.seconds()};

    if (!core_->on_scan(view, this->now().seconds())) {
      ++rejected_scan_count_;
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Rejected malformed LaserScan metadata on %s (size=%zu, total_rejected=%llu).",
        scan_topic_.c_str(), msg->ranges.size(),
        static_cast<unsigned long long>(rejected_scan_count_));
    }

    const auto t_end = std::chrono::steady_clock::now();
    scan_cb_tracker_.record(
      std::chrono::duration<double, std::micro>(t_end - t_start).count());
  }

  void on_cmd(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    const double now_sec = this->now().seconds();
    const bool all_finite =
      std::isfinite(msg->linear.x) && std::isfinite(msg->linear.y) &&
      std::isfinite(msg->linear.z) && std::isfinite(msg->angular.x) &&
      std::isfinite(msg->angular.y) && std::isfinite(msg->angular.z);
    if (all_finite) {
      core_->on_cmd(now_sec, msg->linear.x, msg->angular.z);
    } else {
      ++invalid_cmd_count_;
      constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
      core_->on_cmd(now_sec, kNaN, kNaN);
    }
  }

  void publish_diagnostics(const GuardDecision & decision)
  {
    const double report_clr =
      std::isfinite(decision.min_clearance) ?
      std::clamp(decision.min_clearance, 0.0, SafetyGuardCore::kMaxReportVal) :
      SafetyGuardCore::kMaxReportVal;
    const double report_ittc =
      std::isfinite(decision.min_ittc) ?
      std::clamp(decision.min_ittc, 0.0, SafetyGuardCore::kMaxReportVal) :
      SafetyGuardCore::kMaxReportVal;

    std_msgs::msg::Float32 clear_msg;
    clear_msg.data = static_cast<float>(report_clr);
    clearance_pub_->publish(clear_msg);

    std_msgs::msg::Float32 ittc_msg;
    ittc_msg.data = static_cast<float>(report_ittc);
    ittc_pub_->publish(ittc_msg);

    std_msgs::msg::Float32 vrel_msg;
    vrel_msg.data = static_cast<float>(decision.rel_approach_vel);
    vrel_pub_->publish(vrel_msg);

    std_msgs::msg::String state_msg;
    state_msg.data = state_to_string(decision.state);
    state_pub_->publish(state_msg);

    std_msgs::msg::Bool estop_msg;
    estop_msg.data = decision.estop_active;
    estop_pub_->publish(estop_msg);

    if (decision.state != prev_state_) {
      if (decision.state == GuardState::EMERGENCY_STOP ||
        decision.state == GuardState::SCAN_TIMEOUT)
      {
        RCLCPP_WARN(
          this->get_logger(),
          "AEB state: %s -> %s (clearance=%.2fm, v_rel=%.2fm/s, iTTC=%.2fs, invalid_cmd=%s)",
          state_to_string(prev_state_), state_to_string(decision.state),
          report_clr, decision.rel_approach_vel, report_ittc,
          decision.invalid_cmd ? "true" : "false");
      } else {
        RCLCPP_INFO(
          this->get_logger(),
          "AEB state: %s -> %s (clearance=%.2fm, v_rel=%.2fm/s, iTTC=%.2fs)",
          state_to_string(prev_state_), state_to_string(decision.state),
          report_clr, decision.rel_approach_vel, report_ittc);
      }
      prev_state_ = decision.state;
    }
  }

  void maybe_log_perf(const std::chrono::steady_clock::time_point & now_steady)
  {
    if (perf_log_interval_sec_ <= 0.0) {
      return;
    }
    const double elapsed =
      std::chrono::duration<double>(now_steady - last_perf_log_steady_).count();
    if (elapsed < perf_log_interval_sec_) {
      return;
    }
    last_perf_log_steady_ = now_steady;

    const LatencyStats scan_cb = scan_cb_tracker_.snapshot();
    const LatencyStats scan_dt = scan_period_tracker_.snapshot();
    const LatencyStats loop_cb = loop_cb_tracker_.snapshot();

    RCLCPP_INFO(
      this->get_logger(),
      "Perf scan_cb(us)[p50=%.1f p95=%.1f p99=%.1f max=%.1f n=%zu] "
      "scan_dt(ms)[p50=%.1f p95=%.1f p99=%.1f max=%.1f] "
      "ctrl_cb(us)[p50=%.1f p95=%.1f p99=%.1f max=%.1f] "
      "rejected_scans=%llu invalid_cmds=%llu",
      scan_cb.p50_us, scan_cb.p95_us, scan_cb.p99_us, scan_cb.max_us, scan_cb.count,
      scan_dt.p50_us / 1000.0, scan_dt.p95_us / 1000.0,
      scan_dt.p99_us / 1000.0, scan_dt.max_us / 1000.0,
      loop_cb.p50_us, loop_cb.p95_us, loop_cb.p99_us, loop_cb.max_us,
      static_cast<unsigned long long>(rejected_scan_count_),
      static_cast<unsigned long long>(invalid_cmd_count_));
  }

  void control_loop()
  {
    const auto t_start = std::chrono::steady_clock::now();
    const GuardDecision decision = core_->step(this->now().seconds());

    geometry_msgs::msg::Twist cmd_out;
    cmd_out.linear.x = decision.vx_out;
    cmd_out.angular.z = decision.wz_out;
    cmd_pub_->publish(cmd_out);
    publish_diagnostics(decision);

    if (decision.state == GuardState::SCAN_TIMEOUT) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "No fresh %s received -> holding zero velocity (SCAN_TIMEOUT).", scan_topic_.c_str());
    } else if (decision.invalid_cmd) {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Non-finite cmd_vel received on %s -> EMERGENCY_STOP zero velocity (total=%llu).",
        cmd_in_topic_.c_str(), static_cast<unsigned long long>(invalid_cmd_count_));
    }

    const auto t_end = std::chrono::steady_clock::now();
    loop_cb_tracker_.record(
      std::chrono::duration<double, std::micro>(t_end - t_start).count());
    maybe_log_perf(t_end);
  }

  // Core logic and trackers declared BEFORE ROS entities so callbacks tear down first on shutdown.
  std::string scan_topic_;
  std::string cmd_in_topic_;
  std::string cmd_out_topic_;
  std::string diag_prefix_;

  double perf_log_interval_sec_{5.0};
  std::chrono::steady_clock::time_point last_perf_log_steady_;
  std::chrono::steady_clock::time_point prev_scan_steady_;
  bool has_prev_scan_steady_{false};
  uint64_t rejected_scan_count_{0};
  uint64_t invalid_cmd_count_{0};
  GuardState prev_state_{GuardState::PASS};

  std::unique_ptr<SafetyGuardCore> core_;
  LatencyTracker scan_cb_tracker_;
  LatencyTracker scan_period_tracker_;
  LatencyTracker loop_cb_tracker_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr clearance_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ittc_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr vrel_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyGuardNode>());
  rclcpp::shutdown();
  return 0;
}
