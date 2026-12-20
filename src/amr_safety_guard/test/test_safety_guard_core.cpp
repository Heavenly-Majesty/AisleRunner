#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

#include "amr_safety_guard/latency_tracker.hpp"
#include "amr_safety_guard/safety_guard_core.hpp"

namespace
{

using amr_safety_guard::GuardConfig;
using amr_safety_guard::GuardDecision;
using amr_safety_guard::GuardState;
using amr_safety_guard::LatencyStats;
using amr_safety_guard::LatencyTracker;
using amr_safety_guard::SafetyGuardCore;
using amr_safety_guard::ScanView;
using amr_safety_guard::validate_config;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

std::vector<float> make_front_obstacle(double clearance_m, std::size_t n_beams = 181)
{
  std::vector<float> ranges(n_beams, kInf);
  const float r = static_cast<float>(clearance_m + 0.07);  // front_x(0.25) - laser_x(0.18) = 0.07
  ranges[89] = r;
  ranges[90] = r;
  ranges[91] = r;
  return ranges;
}

ScanView make_scan_view(
  const std::vector<float> & ranges, double stamp_sec,
  double angle_min = -kPi / 2.0, double angle_inc = kDeg,
  double range_min = 0.12, double range_max = 12.0)
{
  return ScanView{ranges.data(), ranges.size(), angle_min, angle_inc, range_min, range_max, stamp_sec};
}

}  // namespace

TEST(ConfigValidation, AcceptsDefaultConfig)
{
  GuardConfig cfg;
  EXPECT_DOUBLE_EQ(cfg.blind_zone_m(), 0.15);
  EXPECT_TRUE(validate_config(cfg).empty());
  EXPECT_NO_THROW(SafetyGuardCore core(cfg));
}

TEST(ConfigValidation, RejectsStopDistInsideBlindZone)
{
  GuardConfig cfg;
  cfg.stop_dist = 0.15;
  EXPECT_FALSE(validate_config(cfg).empty());
  EXPECT_THROW(SafetyGuardCore core(cfg), std::invalid_argument);
}

TEST(ConfigValidation, RejectsNaNAndInvalidBounds)
{
  {
    GuardConfig cfg;
    cfg.stop_dist = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(validate_config(cfg).empty());
  }
  {
    GuardConfig cfg;
    cfg.v_rel_alpha = 0.0;
    EXPECT_FALSE(validate_config(cfg).empty());
  }
  {
    GuardConfig cfg;
    cfg.min_cluster_points = 0;
    EXPECT_FALSE(validate_config(cfg).empty());
  }
  {
    GuardConfig cfg;
    cfg.max_check_dist = cfg.stop_dist + cfg.release_dist_margin;
    EXPECT_FALSE(validate_config(cfg).empty());
  }
  {
    GuardConfig cfg;
    cfg.scan_timeout_sec = -0.1;
    EXPECT_FALSE(validate_config(cfg).empty());
  }
}

TEST(SafetyGuardCoreTest, GeometryBlindZoneAndKthOrderStatistic)
{
  GuardConfig cfg;
  SafetyGuardCore core(cfg);

  // 360 beams covering [-pi, pi)
  std::vector<float> ranges(360, kInf);
  const auto angle_to_idx = [](double deg) -> std::size_t {
    return static_cast<std::size_t>(std::lround(deg + 180.0));
  };

  // Blind zone beam (< min_valid_range 0.22m) -> ignored
  ranges[angle_to_idx(0.0)] = 0.20F;
  // Behind sensor -> ignored
  ranges[angle_to_idx(-180.0)] = 0.30F;
  // Outside corridor (y = 0.50 > 0.26) -> ignored
  ranges[angle_to_idx(90.0)] = 0.50F;
  // Only 1 valid corridor point -> k=2 returns infinity
  ranges[angle_to_idx(2.0)] = 0.27F;
  const ScanView one_pt = make_scan_view(ranges, 1.0, -kPi, kDeg);
  EXPECT_FALSE(std::isfinite(core.compute_min_front_clearance(one_pt)));

  // Second valid point at r=0.47m (clearance ~0.40m) -> k=2 returns ~0.40m
  ranges[angle_to_idx(-2.0)] = 0.47F;
  const ScanView two_pts = make_scan_view(ranges, 1.0, -kPi, kDeg);
  EXPECT_NEAR(core.compute_min_front_clearance(two_pts), 0.40, 2e-3);
}

TEST(SafetyGuardCoreTest, RejectsMalformedScanMetadataAndIgnoresNaNRanges)
{
  GuardConfig cfg;
  SafetyGuardCore core(cfg);

  std::vector<float> empty;
  EXPECT_FALSE(core.on_scan(make_scan_view(empty, 0.0), 0.0));

  std::vector<float> ok_ranges = make_front_obstacle(1.0);
  EXPECT_FALSE(core.on_scan(make_scan_view(ok_ranges, 0.0, kNaN, kDeg), 0.0));
  EXPECT_FALSE(core.on_scan(make_scan_view(ok_ranges, 0.0, -kPi / 2.0, kDeg, 1.0, 0.5), 0.0));
  EXPECT_EQ(core.step(0.1).state, GuardState::SCAN_TIMEOUT);

  // Valid metadata with NaN/Inf points inside ranges[] must still be accepted
  ok_ranges[89] = kNaN;
  ok_ranges[90] = kInf;
  ok_ranges[91] = 1.07F;  // single valid point -> inf clearance under k=2
  EXPECT_TRUE(core.on_scan(make_scan_view(ok_ranges, 0.2), 0.2));
  core.on_cmd(0.2, 0.3, 0.0);
  const GuardDecision d = core.step(0.25);
  EXPECT_EQ(d.state, GuardState::PASS);
  EXPECT_FALSE(std::isfinite(d.min_clearance));
}

TEST(SafetyGuardCoreTest, ScanTimeoutAndRecoveryResetsVelocityState)
{
  GuardConfig cfg;
  SafetyGuardCore core(cfg);

  const auto r1 = make_front_obstacle(1.50);
  const auto r2 = make_front_obstacle(1.45);
  const auto r3 = make_front_obstacle(1.40);

  ASSERT_TRUE(core.on_scan(make_scan_view(r1, 0.0), 0.0));
  ASSERT_TRUE(core.on_scan(make_scan_view(r2, 0.1), 0.1));
  core.on_cmd(0.1, 0.1, 0.0);

  const GuardDecision active = core.step(0.1);
  EXPECT_EQ(active.state, GuardState::PASS);
  EXPECT_NEAR(active.rel_approach_vel, 0.175, 1e-3);  // 0.35 * (0.05 / 0.1)

  // Exceed scan_timeout_sec (0.5s) -> explicit reset
  const GuardDecision timed_out = core.step(0.7);
  EXPECT_EQ(timed_out.state, GuardState::SCAN_TIMEOUT);
  EXPECT_DOUBLE_EQ(timed_out.vx_out, 0.0);
  EXPECT_TRUE(timed_out.estop_active);
  EXPECT_DOUBLE_EQ(timed_out.rel_approach_vel, 0.0);

  // Reconnect starts cleanly without diffing against stale pre-dropout sample
  ASSERT_TRUE(core.on_scan(make_scan_view(r3, 0.8), 0.8));
  core.on_cmd(0.8, 0.1, 0.0);
  const GuardDecision recovered = core.step(0.8);
  EXPECT_EQ(recovered.state, GuardState::PASS);
  EXPECT_DOUBLE_EQ(recovered.rel_approach_vel, 0.0);
}

TEST(SafetyGuardCoreTest, CmdTimeoutStopsRobot)
{
  GuardConfig cfg;
  SafetyGuardCore core(cfg);

  const auto r = make_front_obstacle(1.50);
  ASSERT_TRUE(core.on_scan(make_scan_view(r, 0.0), 0.0));
  core.on_cmd(0.0, 0.3, 0.1);
  EXPECT_EQ(core.step(0.2).state, GuardState::PASS);

  ASSERT_TRUE(core.on_scan(make_scan_view(r, 0.5), 0.5));
  const GuardDecision d = core.step(0.6);
  EXPECT_EQ(d.state, GuardState::CMD_TIMEOUT);
  EXPECT_DOUBLE_EQ(d.vx_out, 0.0);
  EXPECT_DOUBLE_EQ(d.wz_out, 0.0);
  EXPECT_FALSE(d.estop_active);
}

TEST(SafetyGuardCoreTest, NonFiniteVelocityBlockedFailSafe)
{
  GuardConfig cfg;
  SafetyGuardCore core(cfg);

  const auto r = make_front_obstacle(1.50);
  ASSERT_TRUE(core.on_scan(make_scan_view(r, 0.0), 0.0));

  core.on_cmd(0.0, std::numeric_limits<double>::quiet_NaN(), 0.0);
  const GuardDecision d_nan = core.step(0.05);
  EXPECT_EQ(d_nan.state, GuardState::EMERGENCY_STOP);
  EXPECT_DOUBLE_EQ(d_nan.vx_out, 0.0);
  EXPECT_DOUBLE_EQ(d_nan.wz_out, 0.0);
  EXPECT_TRUE(d_nan.estop_active);
  EXPECT_TRUE(d_nan.invalid_cmd);

  core.on_cmd(0.1, 0.2, std::numeric_limits<double>::infinity());
  const GuardDecision d_inf = core.step(0.15);
  EXPECT_EQ(d_inf.state, GuardState::EMERGENCY_STOP);
  EXPECT_DOUBLE_EQ(d_inf.vx_out, 0.0);
  EXPECT_TRUE(d_inf.invalid_cmd);
}

TEST(SafetyGuardCoreTest, StopDistAndIttcBranchesIndependent)
{
  // StopDist-only: clearance 0.20m <= 0.25m while iTTC ~ 4.0s > 0.8s
  {
    SafetyGuardCore core(GuardConfig{});
    const auto r = make_front_obstacle(0.20);
    ASSERT_TRUE(core.on_scan(make_scan_view(r, 0.0), 0.0));
    core.on_cmd(0.0, 0.05, 0.0);
    const GuardDecision d = core.step(0.0);
    EXPECT_EQ(d.state, GuardState::EMERGENCY_STOP);
    EXPECT_DOUBLE_EQ(d.vx_out, 0.0);
    EXPECT_TRUE(d.estop_active);
    EXPECT_GT(d.min_ittc, 0.8);
  }

  // iTTC-only: clearance 0.30m > 0.25m while iTTC ~ 0.60s <= 0.80s
  {
    SafetyGuardCore core(GuardConfig{});
    const auto r = make_front_obstacle(0.30);
    ASSERT_TRUE(core.on_scan(make_scan_view(r, 0.0), 0.0));
    core.on_cmd(0.0, 0.50, 0.0);
    const GuardDecision d = core.step(0.0);
    EXPECT_EQ(d.state, GuardState::EMERGENCY_STOP);
    EXPECT_DOUBLE_EQ(d.vx_out, 0.0);
    EXPECT_TRUE(d.estop_active);
    EXPECT_GT(d.min_clearance, 0.25);
    EXPECT_LE(d.min_ittc, 0.80);
  }
}

TEST(SafetyGuardCoreTest, ZeroCmdFlickerCannotBypassEstopHoldAndHysteresis)
{
  SafetyGuardCore core(GuardConfig{});
  const auto close = make_front_obstacle(0.20);
  const auto band = make_front_obstacle(0.30);  // inside [0.25, 0.37] hysteresis band
  const auto clear = make_front_obstacle(1.00);

  ASSERT_TRUE(core.on_scan(make_scan_view(close, 1.0), 1.0));
  core.on_cmd(1.0, 0.5, 0.0);
  EXPECT_EQ(core.step(1.0).state, GuardState::EMERGENCY_STOP);

  // In-place turn / zero command is allowed to pass through for escape...
  core.on_cmd(1.1, 0.0, 0.4);
  const GuardDecision spin = core.step(1.1);
  EXPECT_EQ(spin.state, GuardState::PASS);
  EXPECT_DOUBLE_EQ(spin.vx_out, 0.0);
  EXPECT_DOUBLE_EQ(spin.wz_out, 0.4);

  // ...but resuming forward motion inside hysteresis band stays stopped.
  ASSERT_TRUE(core.on_scan(make_scan_view(band, 1.2), 1.2));
  core.on_cmd(1.2, 0.5, 0.0);
  EXPECT_EQ(core.step(1.2).state, GuardState::EMERGENCY_STOP);

  // Clear obstacle before hold time (0.5s) elapses stays stopped.
  ASSERT_TRUE(core.on_scan(make_scan_view(clear, 1.3), 1.3));
  core.on_cmd(1.3, 0.5, 0.0);
  EXPECT_EQ(core.step(1.3).state, GuardState::EMERGENCY_STOP);

  // After hold time (1.55 - 1.0 = 0.55 >= 0.5) and clear margin -> releases.
  ASSERT_TRUE(core.on_scan(make_scan_view(clear, 1.55), 1.55));
  core.on_cmd(1.55, 0.5, 0.0);
  const GuardDecision released = core.step(1.55);
  EXPECT_EQ(released.state, GuardState::PASS);
  EXPECT_DOUBLE_EQ(released.vx_out, 0.5);
}

TEST(SafetyGuardCoreTest, LowPassJumpResetAndSimClockRollback)
{
  SafetyGuardCore core(GuardConfig{});
  const auto r1 = make_front_obstacle(1.50);
  const auto r2 = make_front_obstacle(1.45);
  const auto r3 = make_front_obstacle(1.40);
  const auto r_jump = make_front_obstacle(0.50);  // delta = -0.90 > jump_reset_dist(0.60)

  ASSERT_TRUE(core.on_scan(make_scan_view(r1, 1.0), 1.0));
  ASSERT_TRUE(core.on_scan(make_scan_view(r2, 1.1), 1.1));
  ASSERT_TRUE(core.on_scan(make_scan_view(r3, 1.2), 1.2));
  core.on_cmd(1.2, 0.1, 0.0);
  EXPECT_GT(core.step(1.2).rel_approach_vel, 0.25);

  ASSERT_TRUE(core.on_scan(make_scan_view(r_jump, 1.3), 1.3));
  core.on_cmd(1.3, 0.1, 0.0);
  EXPECT_DOUBLE_EQ(core.step(1.3).rel_approach_vel, 0.0);

  // Clock jump backward should resync cleanly without false timeout
  ASSERT_TRUE(core.on_scan(make_scan_view(r1, 0.1), 1.35));
  core.on_cmd(0.1, 0.1, 0.0);
  EXPECT_EQ(core.step(0.2).state, GuardState::PASS);
}

TEST(LatencyTrackerTest, NearestRankPercentilesAndRingWrap)
{
  LatencyTracker full(100);
  for (int i = 1; i <= 100; ++i) {
    full.record(static_cast<double>(i));
  }
  full.record(-5.0);  // ignored
  full.record(std::numeric_limits<double>::quiet_NaN());  // ignored

  const LatencyStats s = full.snapshot();
  EXPECT_EQ(s.count, 100U);
  EXPECT_DOUBLE_EQ(s.mean_us, 50.5);
  EXPECT_DOUBLE_EQ(s.p50_us, 50.0);
  EXPECT_DOUBLE_EQ(s.p95_us, 95.0);
  EXPECT_DOUBLE_EQ(s.p99_us, 99.0);
  EXPECT_DOUBLE_EQ(s.max_us, 100.0);

  LatencyTracker ring(4);
  for (double v : {10.0, 20.0, 30.0, 40.0, 50.0}) {
    ring.record(v);
  }
  const LatencyStats rs = ring.snapshot();
  EXPECT_EQ(rs.count, 4U);
  EXPECT_DOUBLE_EQ(rs.mean_us, 35.0);
  EXPECT_DOUBLE_EQ(rs.max_us, 50.0);
}
