#pragma once

#include <algorithm>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

namespace amr_safety_guard
{

enum class GuardState
{
  PASS,
  EMERGENCY_STOP,
  SCAN_TIMEOUT,
  CMD_TIMEOUT
};

const char * state_to_string(GuardState state) noexcept;

struct GuardConfig
{
  // Geometry (aligned with delivery_amr 0.50m x 0.42m and laser at x=0.18m)
  double robot_front_x{0.25};
  double corridor_half_width{0.26};
  double laser_x_offset{0.18};
  double laser_y_offset{0.0};
  double laser_yaw_offset{0.0};
  double min_valid_range{0.22};
  double max_check_dist{3.0};
  // Order statistic (k-th smallest clearance inside corridor, not spatial clustering).
  std::size_t min_cluster_points{2};

  // Hard AEB thresholds
  double stop_dist{0.25};
  double ittc_stop_sec{0.8};
  double release_dist_margin{0.12};
  double release_ittc_margin{0.4};
  double estop_hold_sec{0.5};

  // Closing-velocity low-pass filter
  double v_rel_alpha{0.35};
  double jump_reset_dist{0.60};
  double v_rel_clamp_mps{3.0};

  // Watchdog timeouts
  double scan_timeout_sec{0.5};
  double cmd_timeout_sec{0.5};

  double blind_zone_m() const noexcept
  {
    return std::max(0.0, laser_x_offset + min_valid_range - robot_front_x);
  }
};

// Returns empty string if valid; otherwise describes the first violated constraint.
std::string validate_config(const GuardConfig & cfg);

// Non-owning view over LaserScan ranges (zero-copy C++17 alternative to std::span).
struct ScanView
{
  const float * ranges{nullptr};
  std::size_t size{0};
  double angle_min{0.0};
  double angle_increment{0.0};
  double range_min{0.0};
  double range_max{0.0};
  double stamp_sec{0.0};
};

bool is_valid_scan_metadata(const ScanView & scan) noexcept;

struct GuardDecision
{
  GuardState state{GuardState::SCAN_TIMEOUT};
  double vx_out{0.0};
  double wz_out{0.0};
  double min_clearance{std::numeric_limits<double>::infinity()};
  double min_ittc{99.0};
  double rel_approach_vel{0.0};
  bool estop_active{true};
  bool invalid_cmd{false};
};

class SafetyGuardCore
{
public:
  static constexpr double kClearanceInf = std::numeric_limits<double>::infinity();
  static constexpr double kMaxReportVal = 99.0;
  static constexpr double kMinDiffDtSec = 0.01;
  static constexpr double kMaxDiffDtSec = 0.5;
  static constexpr std::size_t kInitialClearanceCap = 512;

  explicit SafetyGuardCore(GuardConfig config);

  const GuardConfig & config() const noexcept { return config_; }

  // Returns false (fail-safe: watchdog not refreshed) if scan metadata or recv_time is invalid.
  bool on_scan(const ScanView & scan, double recv_time_sec);

  // Records latest command; non-finite vx/wz is retained so step() immediately stops fail-safe.
  void on_cmd(double recv_time_sec, double vx, double wz) noexcept;

  GuardDecision step(double now_sec) noexcept;

  // Exposed for direct unit testing; reuses internal buffer (zero heap alloc after construction).
  double compute_min_front_clearance(const ScanView & scan);

private:
  static double safe_elapsed_sec(double now_sec, double & ref_sec) noexcept;
  void reset_scan_velocity_state() noexcept;

  GuardConfig config_;
  std::vector<double> clearances_buffer_;

  double last_scan_recv_time_sec_{0.0};
  double last_cmd_recv_time_sec_{0.0};
  double prev_scan_stamp_sec_{0.0};
  double estop_enter_time_sec_{0.0};

  bool has_scan_{false};
  bool has_cmd_{false};
  bool has_prev_scan_stamp_{false};
  bool in_estop_{false};

  double latest_clearance_{kClearanceInf};
  double prev_clearance_{kClearanceInf};
  double filtered_v_rel_{0.0};

  double latest_vx_{0.0};
  double latest_wz_{0.0};
};

}  // namespace amr_safety_guard
