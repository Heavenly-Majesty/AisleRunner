#include "amr_safety_guard/safety_guard_core.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace amr_safety_guard
{

const char * state_to_string(GuardState state) noexcept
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

std::string validate_config(const GuardConfig & cfg)
{
  const bool all_finite =
    std::isfinite(cfg.robot_front_x) &&
    std::isfinite(cfg.corridor_half_width) &&
    std::isfinite(cfg.laser_x_offset) &&
    std::isfinite(cfg.laser_y_offset) &&
    std::isfinite(cfg.laser_yaw_offset) &&
    std::isfinite(cfg.min_valid_range) &&
    std::isfinite(cfg.max_check_dist) &&
    std::isfinite(cfg.stop_dist) &&
    std::isfinite(cfg.ittc_stop_sec) &&
    std::isfinite(cfg.release_dist_margin) &&
    std::isfinite(cfg.release_ittc_margin) &&
    std::isfinite(cfg.estop_hold_sec) &&
    std::isfinite(cfg.v_rel_alpha) &&
    std::isfinite(cfg.jump_reset_dist) &&
    std::isfinite(cfg.v_rel_clamp_mps) &&
    std::isfinite(cfg.scan_timeout_sec) &&
    std::isfinite(cfg.cmd_timeout_sec);
  if (!all_finite) {
    return "All floating-point parameters must be finite.";
  }
  if (cfg.robot_front_x <= 0.0) {
    return "robot_front_x must be > 0.";
  }
  if (cfg.corridor_half_width <= 0.0) {
    return "corridor_half_width must be > 0.";
  }
  if (cfg.min_valid_range < 0.0) {
    return "min_valid_range must be >= 0.";
  }
  if (cfg.min_cluster_points < 1) {
    return "min_cluster_points must be >= 1.";
  }
  if (cfg.stop_dist <= cfg.blind_zone_m()) {
    return "stop_dist must be strictly greater than blind_zone_m().";
  }
  if (cfg.ittc_stop_sec <= 0.0) {
    return "ittc_stop_sec must be > 0.";
  }
  if (cfg.release_dist_margin < 0.0 || cfg.release_ittc_margin < 0.0 || cfg.estop_hold_sec < 0.0) {
    return "release margins and estop_hold_sec must be >= 0.";
  }
  if (cfg.max_check_dist <= cfg.stop_dist + cfg.release_dist_margin) {
    return "max_check_dist must be > stop_dist + release_dist_margin.";
  }
  if (cfg.v_rel_alpha <= 0.0 || cfg.v_rel_alpha > 1.0) {
    return "v_rel_alpha must be in (0, 1].";
  }
  if (cfg.jump_reset_dist <= 0.0 || cfg.v_rel_clamp_mps <= 0.0) {
    return "jump_reset_dist and v_rel_clamp_mps must be > 0.";
  }
  if (cfg.scan_timeout_sec <= 0.0 || cfg.cmd_timeout_sec <= 0.0) {
    return "scan_timeout_sec and cmd_timeout_sec must be > 0.";
  }
  return "";
}

bool is_valid_scan_metadata(const ScanView & scan) noexcept
{
  if (scan.ranges == nullptr || scan.size == 0) {
    return false;
  }
  if (!std::isfinite(scan.angle_min) || !std::isfinite(scan.angle_increment) ||
    !std::isfinite(scan.range_min) || !std::isfinite(scan.range_max) ||
    !std::isfinite(scan.stamp_sec))
  {
    return false;
  }
  if (scan.range_min < 0.0 || scan.range_max <= 0.0 || scan.range_max < scan.range_min) {
    return false;
  }
  return true;
}

SafetyGuardCore::SafetyGuardCore(GuardConfig config)
: config_(config)
{
  const std::string err = validate_config(config_);
  if (!err.empty()) {
    throw std::invalid_argument("Invalid GuardConfig: " + err);
  }
  clearances_buffer_.reserve(kInitialClearanceCap);
}

double SafetyGuardCore::compute_min_front_clearance(const ScanView & scan)
{
  if (!is_valid_scan_metadata(scan)) {
    return kClearanceInf;
  }

  const double r_min = std::max(scan.range_min, config_.min_valid_range);
  const double r_max = scan.range_max;

  clearances_buffer_.clear();
  for (std::size_t i = 0; i < scan.size; ++i) {
    const float r_raw = scan.ranges[i];
    if (!std::isfinite(r_raw)) {
      continue;
    }
    const double r = static_cast<double>(r_raw);
    if (r < r_min || r > r_max) {
      continue;
    }

    const double angle =
      scan.angle_min + static_cast<double>(i) * scan.angle_increment + config_.laser_yaw_offset;
    const double c = std::cos(angle);
    if (c <= 0.0) {
      continue;
    }

    const double x_base = config_.laser_x_offset + r * c;
    const double y_base = config_.laser_y_offset + r * std::sin(angle);
    if (x_base <= 0.05 || std::abs(y_base) > config_.corridor_half_width) {
      continue;
    }

    const double clearance = std::max(0.0, x_base - config_.robot_front_x);
    if (clearance <= config_.max_check_dist) {
      clearances_buffer_.push_back(clearance);
    }
  }

  if (clearances_buffer_.size() < config_.min_cluster_points) {
    return kClearanceInf;
  }

  const std::size_t kth_idx = config_.min_cluster_points - 1;
  std::nth_element(
    clearances_buffer_.begin(),
    clearances_buffer_.begin() + static_cast<std::ptrdiff_t>(kth_idx),
    clearances_buffer_.end());
  return clearances_buffer_[kth_idx];
}

bool SafetyGuardCore::on_scan(const ScanView & scan, double recv_time_sec)
{
  if (!std::isfinite(recv_time_sec) || !is_valid_scan_metadata(scan)) {
    return false;
  }

  const double clearance = compute_min_front_clearance(scan);
  if (!has_prev_scan_stamp_) {
    prev_scan_stamp_sec_ = scan.stamp_sec;
    prev_clearance_ = clearance;
    filtered_v_rel_ = 0.0;
    has_prev_scan_stamp_ = true;
  } else {
    const double dt = scan.stamp_sec - prev_scan_stamp_sec_;
    if (dt < 0.0 || dt > kMaxDiffDtSec) {
      filtered_v_rel_ = 0.0;
      prev_scan_stamp_sec_ = scan.stamp_sec;
      prev_clearance_ = clearance;
    } else if (dt > kMinDiffDtSec) {
      if (std::isfinite(clearance) && std::isfinite(prev_clearance_)) {
        const double delta = clearance - prev_clearance_;
        if (std::abs(delta) > config_.jump_reset_dist) {
          filtered_v_rel_ = 0.0;
        } else {
          const double raw_v_rel =
            std::clamp(-delta / dt, -config_.v_rel_clamp_mps, config_.v_rel_clamp_mps);
          filtered_v_rel_ =
            config_.v_rel_alpha * raw_v_rel + (1.0 - config_.v_rel_alpha) * filtered_v_rel_;
        }
      } else {
        filtered_v_rel_ = 0.0;
      }
      prev_scan_stamp_sec_ = scan.stamp_sec;
      prev_clearance_ = clearance;
    }
  }

  latest_clearance_ = clearance;
  last_scan_recv_time_sec_ = recv_time_sec;
  has_scan_ = true;
  return true;
}

void SafetyGuardCore::on_cmd(double recv_time_sec, double vx, double wz) noexcept
{
  if (!std::isfinite(recv_time_sec)) {
    return;
  }
  latest_vx_ = vx;
  latest_wz_ = wz;
  last_cmd_recv_time_sec_ = recv_time_sec;
  has_cmd_ = true;
}

double SafetyGuardCore::safe_elapsed_sec(double now_sec, double & ref_sec) noexcept
{
  if (!std::isfinite(now_sec) || !std::isfinite(ref_sec)) {
    ref_sec = std::isfinite(now_sec) ? now_sec : 0.0;
    return 0.0;
  }
  const double dt = now_sec - ref_sec;
  if (dt < 0.0) {
    ref_sec = now_sec;
    return 0.0;
  }
  return dt;
}

void SafetyGuardCore::reset_scan_velocity_state() noexcept
{
  filtered_v_rel_ = 0.0;
  has_prev_scan_stamp_ = false;
  prev_clearance_ = kClearanceInf;
}

GuardDecision SafetyGuardCore::step(double now_sec) noexcept
{
  // 1. Scan watchdog (fail-safe zero output + explicit velocity state reset)
  if (!std::isfinite(now_sec) || !has_scan_ ||
    safe_elapsed_sec(now_sec, last_scan_recv_time_sec_) > config_.scan_timeout_sec)
  {
    in_estop_ = false;
    reset_scan_velocity_state();
    return GuardDecision{
      GuardState::SCAN_TIMEOUT, 0.0, 0.0, kClearanceInf, kMaxReportVal, 0.0, true, false};
  }

  const double min_clearance = latest_clearance_;

  // 2. Command watchdog
  if (!has_cmd_ || safe_elapsed_sec(now_sec, last_cmd_recv_time_sec_) > config_.cmd_timeout_sec) {
    in_estop_ = false;
    return GuardDecision{
      GuardState::CMD_TIMEOUT, 0.0, 0.0, min_clearance, kMaxReportVal, filtered_v_rel_, false, false};
  }

  // 3. Reject non-finite velocity commands immediately (fail-safe zero output)
  if (!std::isfinite(latest_vx_) || !std::isfinite(latest_wz_)) {
    return GuardDecision{
      GuardState::EMERGENCY_STOP, 0.0, 0.0, min_clearance, kMaxReportVal, filtered_v_rel_, true,
      true};
  }

  // 4. Allow stop / in-place turn / reverse without clearing estop hold timer
  if (latest_vx_ <= 0.01) {
    return GuardDecision{
      GuardState::PASS, latest_vx_, latest_wz_, min_clearance, kMaxReportVal, filtered_v_rel_,
      false, false};
  }

  // 5. Closing velocity & dual-branch AEB decision (stop_dist OR iTTC)
  const double v_closing = std::max(latest_vx_, filtered_v_rel_);
  double min_ittc = kMaxReportVal;
  if (std::isfinite(min_clearance)) {
    min_ittc = (min_clearance <= 0.0) ? 0.0 : std::min(min_clearance / v_closing, kMaxReportVal);
  }

  const bool estop_trigger =
    (min_clearance <= config_.stop_dist) || (min_ittc <= config_.ittc_stop_sec);
  const bool estop_clear =
    (min_clearance >= config_.stop_dist + config_.release_dist_margin) &&
    (min_ittc >= config_.ittc_stop_sec + config_.release_ittc_margin);

  if (in_estop_) {
    const double held_sec = safe_elapsed_sec(now_sec, estop_enter_time_sec_);
    if (estop_clear && held_sec >= config_.estop_hold_sec) {
      in_estop_ = false;
    }
  } else if (estop_trigger) {
    in_estop_ = true;
    estop_enter_time_sec_ = now_sec;
  }

  if (in_estop_) {
    return GuardDecision{
      GuardState::EMERGENCY_STOP, 0.0, 0.0, min_clearance, min_ittc, filtered_v_rel_, true, false};
  }
  return GuardDecision{
    GuardState::PASS, latest_vx_, latest_wz_, min_clearance, min_ittc, filtered_v_rel_, false,
    false};
}

}  // namespace amr_safety_guard
