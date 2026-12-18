#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/condition_node.h"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = std::numeric_limits<double>::infinity();

struct BtContext
{
  bool emergency_stop{false};
  bool can_overtake{false};
  bool should_follow{false};

  geometry_msgs::msg::Twist pp_cmd;
  geometry_msgs::msg::Twist follow_cmd;
  geometry_msgs::msg::Twist ftg_cmd;
  geometry_msgs::msg::Twist out_cmd;

  double front_clearance{kInf};
  double min_ittc{99.0};
  double goal_angle{0.0};
  double ftg_best_theta{0.0};
  double ftg_best_clearance{0.0};
};

class IsEmergencyStop : public BT::ConditionNode
{
public:
  IsEmergencyStop(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<BtContext> ctx)
  : BT::ConditionNode(name, config), ctx_(std::move(ctx))
  {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override
  {
    return ctx_->emergency_stop ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  std::shared_ptr<BtContext> ctx_;
};

class CanOvertake : public BT::ConditionNode
{
public:
  CanOvertake(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<BtContext> ctx)
  : BT::ConditionNode(name, config), ctx_(std::move(ctx))
  {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override
  {
    return ctx_->can_overtake ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  std::shared_ptr<BtContext> ctx_;
};

class ShouldFollow : public BT::ConditionNode
{
public:
  ShouldFollow(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<BtContext> ctx)
  : BT::ConditionNode(name, config), ctx_(std::move(ctx))
  {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override
  {
    return ctx_->should_follow ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  std::shared_ptr<BtContext> ctx_;
};

class ActionEmergencyStop : public BT::SyncActionNode
{
public:
  ActionEmergencyStop(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<BtContext> ctx)
  : BT::SyncActionNode(name, config), ctx_(std::move(ctx))
  {}

  static BT::PortsList providedPorts()
  {
    return {BT::OutputPort<std::string>("state_out")};
  }

  BT::NodeStatus tick() override
  {
    ctx_->out_cmd = geometry_msgs::msg::Twist();
    const auto res = setOutput("state_out", std::string("EMERGENCY_STOP"));
    (void)res;
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<BtContext> ctx_;
};

class ActionFollowTheGap : public BT::SyncActionNode
{
public:
  ActionFollowTheGap(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<BtContext> ctx)
  : BT::SyncActionNode(name, config), ctx_(std::move(ctx))
  {}

  static BT::PortsList providedPorts()
  {
    return {BT::OutputPort<std::string>("state_out")};
  }

  BT::NodeStatus tick() override
  {
    ctx_->out_cmd = ctx_->ftg_cmd;
    const auto res = setOutput("state_out", std::string("OVERTAKE"));
    (void)res;
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<BtContext> ctx_;
};

class ActionFollowLead : public BT::SyncActionNode
{
public:
  ActionFollowLead(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<BtContext> ctx)
  : BT::SyncActionNode(name, config), ctx_(std::move(ctx))
  {}

  static BT::PortsList providedPorts()
  {
    return {BT::OutputPort<std::string>("state_out")};
  }

  BT::NodeStatus tick() override
  {
    ctx_->out_cmd = ctx_->follow_cmd;
    const auto res = setOutput("state_out", std::string("FOLLOW"));
    (void)res;
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<BtContext> ctx_;
};

class ActionCruise : public BT::SyncActionNode
{
public:
  ActionCruise(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<BtContext> ctx)
  : BT::SyncActionNode(name, config), ctx_(std::move(ctx))
  {}

  static BT::PortsList providedPorts()
  {
    return {BT::OutputPort<std::string>("state_out")};
  }

  BT::NodeStatus tick() override
  {
    ctx_->out_cmd = ctx_->pp_cmd;
    const auto res = setOutput("state_out", std::string("CRUISE"));
    (void)res;
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<BtContext> ctx_;
};

struct Point2D
{
  double x;
  double y;
};
}  // namespace

class BehaviorBtNode : public rclcpp::Node
{
public:
  BehaviorBtNode()
  : Node("amr_behavior_bt"),
    ctx_(std::make_shared<BtContext>()),
    last_scan_time_(0, 0, this->get_clock()->get_clock_type()),
    last_pp_cmd_time_(0, 0, this->get_clock()->get_clock_type()),
    overtake_enter_time_(0, 0, this->get_clock()->get_clock_type())
  {
    // 话题与坐标系配置
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/scan");
    plan_topic_ = this->declare_parameter<std::string>("plan_topic", "/plan");
    pp_cmd_topic_ = this->declare_parameter<std::string>("pp_cmd_topic", "/cmd_vel_pp");
    cmd_out_topic_ = this->declare_parameter<std::string>("cmd_out_topic", "/cmd_vel_bt");
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
    bt_xml_path_ = this->declare_parameter<std::string>("bt_xml_path", "");

    // 车体与雷达几何（对齐 delivery_amr 0.50m x 0.42m, laser_joint x=0.18m）
    robot_front_x_ = this->declare_parameter<double>("robot_front_x", 0.25);
    corridor_half_width_ = this->declare_parameter<double>("corridor_half_width", 0.26);
    laser_x_offset_ = this->declare_parameter<double>("laser_x_offset", 0.18);
    laser_y_offset_ = this->declare_parameter<double>("laser_y_offset", 0.0);
    laser_yaw_offset_ = this->declare_parameter<double>("laser_yaw_offset", 0.0);
    min_valid_range_ = this->declare_parameter<double>("min_valid_range", 0.22);
    max_check_dist_ = this->declare_parameter<double>("max_check_dist", 3.5);
    min_cluster_points_ = std::max<int64_t>(
      1, this->declare_parameter<int64_t>("min_cluster_points", 2));

    // BT 状态切换阈值（带防震荡迟滞与原地脱困窗口）
    bt_hard_estop_dist_ = this->declare_parameter<double>("bt_hard_estop_dist", 0.20);
    bt_estop_dist_ = this->declare_parameter<double>("bt_estop_dist", 0.28);
    bt_estop_ittc_ = this->declare_parameter<double>("bt_estop_ittc", 0.90);
    bt_dynamic_vrel_thresh_ = this->declare_parameter<double>("bt_dynamic_vrel_thresh", 0.12);

    overtake_trigger_dist_ = this->declare_parameter<double>("overtake_trigger_dist", 1.50);
    overtake_release_dist_ = this->declare_parameter<double>("overtake_release_dist", 1.85);
    overtake_goal_clear_dist_ = this->declare_parameter<double>("overtake_goal_clear_dist", 1.25);
    min_overtake_hold_sec_ = this->declare_parameter<double>("min_overtake_hold_sec", 0.80);
    side_clear_x_min_ = this->declare_parameter<double>("side_clear_x_min", -0.35);
    side_clear_x_max_ = this->declare_parameter<double>("side_clear_x_max", 0.55);
    side_clear_y_inner_ = this->declare_parameter<double>("side_clear_y_inner", 0.16);
    side_clear_y_outer_ = this->declare_parameter<double>("side_clear_y_outer", 0.65);

    follow_trigger_dist_ = this->declare_parameter<double>("follow_trigger_dist", 1.80);
    follow_release_dist_ = this->declare_parameter<double>("follow_release_dist", 2.10);
    follow_target_dist_ = this->declare_parameter<double>("follow_target_dist", 0.85);
    follow_stop_dist_ = this->declare_parameter<double>("follow_stop_dist", 0.45);
    follow_k_dist_ = this->declare_parameter<double>("follow_k_dist", 0.60);
    follow_max_vel_ = this->declare_parameter<double>("follow_max_vel", 0.30);

    // Goal-Biased Follow-the-Gap 参数（适配 mu=0.6 固定四轮底盘）
    goal_lookahead_dist_ = this->declare_parameter<double>("goal_lookahead_dist", 1.20);
    ftg_fov_half_rad_ = this->declare_parameter<double>("ftg_fov_half_rad", 95.0 * kPi / 180.0);
    ftg_angle_step_rad_ = this->declare_parameter<double>("ftg_angle_step_rad", 2.0 * kPi / 180.0);
    ftg_inflation_radius_ = this->declare_parameter<double>("ftg_inflation_radius", 0.30);
    ftg_max_range_ = this->declare_parameter<double>("ftg_max_range", 3.0);
    ftg_gap_min_dist_ = this->declare_parameter<double>("ftg_gap_min_dist", 1.05);
    ftg_gap_min_floor_ = this->declare_parameter<double>("ftg_gap_min_floor", 0.55);
    ftg_gap_max_ceil_ = this->declare_parameter<double>("ftg_gap_max_ceil", 1.75);
    ftg_gap_front_margin_ = this->declare_parameter<double>("ftg_gap_front_margin", 0.30);
    ftg_min_gap_bins_ = std::max<int64_t>(
      1, this->declare_parameter<int64_t>("ftg_min_gap_bins", 2));

    ftg_min_vel_ = this->declare_parameter<double>("ftg_min_vel", 0.10);
    ftg_max_vel_ = this->declare_parameter<double>("ftg_max_vel", 0.22);
    ftg_steer_gain_ = this->declare_parameter<double>("ftg_steer_gain", 2.40);
    ftg_max_wz_ = this->declare_parameter<double>("ftg_max_wz", 1.00);
    ftg_pivot_angle_rad_ = this->declare_parameter<double>("ftg_pivot_angle_rad", 0.50);
    ftg_close_pivot_dist_ = this->declare_parameter<double>("ftg_close_pivot_dist", 0.75);
    ftg_close_pivot_angle_rad_ =
      this->declare_parameter<double>("ftg_close_pivot_angle_rad", 0.24);

    ftg_w_depth_ = this->declare_parameter<double>("ftg_w_depth", 0.55);
    ftg_w_goal_ = this->declare_parameter<double>("ftg_w_goal", 0.55);
    ftg_w_smooth_ = this->declare_parameter<double>("ftg_w_smooth", 0.45);
    ftg_w_edge_ = this->declare_parameter<double>("ftg_w_edge", 0.85);
    ftg_w_side_ = this->declare_parameter<double>("ftg_w_side", 0.65);

    // 频率与超时保护
    const double tick_freq_hz = std::max(1.0, this->declare_parameter<double>("tick_freq_hz", 20.0));
    scan_timeout_sec_ = this->declare_parameter<double>("scan_timeout_sec", 0.5);
    pp_cmd_timeout_sec_ = this->declare_parameter<double>("pp_cmd_timeout_sec", 0.5);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_,
      rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        latest_scan_ = msg;
        last_scan_time_ = this->now();
        has_scan_ = true;
      });

    // 对齐 goal_to_plan_bridge 的 TRANSIENT_LOCAL 发布 QoS
    const auto plan_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    plan_sub_ = this->create_subscription<nav_msgs::msg::Path>(
      plan_topic_,
      plan_qos,
      [this](const nav_msgs::msg::Path::SharedPtr msg) {
        latest_plan_ = msg;
      });

    pp_cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      pp_cmd_topic_,
      10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        latest_pp_cmd_ = *msg;
        last_pp_cmd_time_ = this->now();
        has_pp_cmd_ = true;
      });

    estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/safety_guard/estop_active",
      10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        guard_estop_active_ = msg->data;
      });

    vrel_sub_ = this->create_subscription<std_msgs::msg::Float32>(
      "/safety_guard/rel_approach_vel",
      10,
      [this](const std_msgs::msg::Float32::SharedPtr msg) {
        guard_v_rel_ = static_cast<double>(msg->data);
      });

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_out_topic_, 10);
    state_pub_ = this->create_publisher<std_msgs::msg::String>("/bt/state", 10);
    ftg_angle_pub_ = this->create_publisher<std_msgs::msg::Float32>("/bt/ftg_steer_deg", 10);
    goal_angle_pub_ = this->create_publisher<std_msgs::msg::Float32>("/bt/goal_angle_deg", 10);

    // 注册 BehaviorTree.CPP v4 节点并加载 XML
    factory_.registerNodeType<IsEmergencyStop>("IsEmergencyStop", ctx_);
    factory_.registerNodeType<CanOvertake>("CanOvertake", ctx_);
    factory_.registerNodeType<ShouldFollow>("ShouldFollow", ctx_);
    factory_.registerNodeType<ActionEmergencyStop>("ActionEmergencyStop", ctx_);
    factory_.registerNodeType<ActionFollowTheGap>("ActionFollowTheGap", ctx_);
    factory_.registerNodeType<ActionFollowLead>("ActionFollowLead", ctx_);
    factory_.registerNodeType<ActionCruise>("ActionCruise", ctx_);

    std::string xml_file = bt_xml_path_;
    if (xml_file.empty()) {
      xml_file =
        ament_index_cpp::get_package_share_directory("amr_behavior_bt") +
        "/behavior_trees/drive_decision.xml";
    }

    blackboard_ = BT::Blackboard::create();
    blackboard_->set<std::string>("bt_state", "INIT");
    tree_ = factory_.createTreeFromFile(xml_file, blackboard_);

    const auto period = std::chrono::duration<double>(1.0 / tick_freq_hz);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      [this]() { this->tick_loop(); });

    RCLCPP_INFO(
      this->get_logger(),
      "BehaviorTree v4 ready: %s -> %s (xml=%s, freq=%.1fHz, overtake=%.2f/%.2fm, "
      "gap=[%.2f..%.2f]m, inf=%.2fm, wz_max=%.2f)",
      pp_cmd_topic_.c_str(), cmd_out_topic_.c_str(), xml_file.c_str(),
      tick_freq_hz, overtake_trigger_dist_, overtake_release_dist_,
      ftg_gap_min_floor_, ftg_gap_max_ceil_, ftg_inflation_radius_, ftg_max_wz_);
  }

private:
  double safe_elapsed_sec(const rclcpp::Time & now, rclcpp::Time & ref) const
  {
    const double dt = (now - ref).seconds();
    if (dt < 0.0) {
      ref = now;
      return 0.0;
    }
    return dt;
  }

  double compute_goal_angle()
  {
    if (!latest_plan_ || latest_plan_->poses.empty()) {
      return 0.0;
    }

    geometry_msgs::msg::TransformStamped tf_msg;
    try {
      tf_msg = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "TF %s -> %s unavailable (%s); defaulting goal_angle to 0.0",
        map_frame_.c_str(), base_frame_.c_str(), ex.what());
      return 0.0;
    }

    const double rx = tf_msg.transform.translation.x;
    const double ry = tf_msg.transform.translation.y;
    const auto & qmsg = tf_msg.transform.rotation;
    tf2::Quaternion q(qmsg.x, qmsg.y, qmsg.z, qmsg.w);
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    (void)roll;
    (void)pitch;

    const auto & poses = latest_plan_->poses;
    std::size_t closest_idx = 0;
    double best_d2 = kInf;
    for (std::size_t i = 0; i < poses.size(); ++i) {
      const double dx = poses[i].pose.position.x - rx;
      const double dy = poses[i].pose.position.y - ry;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        closest_idx = i;
      }
    }

    std::size_t target_idx = poses.size() - 1;
    for (std::size_t i = closest_idx; i < poses.size(); ++i) {
      const double dx = poses[i].pose.position.x - rx;
      const double dy = poses[i].pose.position.y - ry;
      if (std::hypot(dx, dy) >= goal_lookahead_dist_) {
        target_idx = i;
        break;
      }
    }

    const double gx = poses[target_idx].pose.position.x - rx;
    const double gy = poses[target_idx].pose.position.y - ry;
    const double x_body = gx * std::cos(yaw) + gy * std::sin(yaw);
    const double y_body = -gx * std::sin(yaw) + gy * std::cos(yaw);
    return std::atan2(y_body, x_body);
  }

  void extract_scan_geometry(
    const sensor_msgs::msg::LaserScan & scan,
    std::vector<Point2D> & forward_pts,
    double & front_clearance,
    bool & obstacle_side_occupied) const
  {
    const std::size_t n = scan.ranges.size();
    const double r_min = std::max(static_cast<double>(scan.range_min), min_valid_range_);
    const double r_max = static_cast<double>(scan.range_max);

    std::vector<double> front_clearances;
    front_clearances.reserve(64);
    forward_pts.clear();
    forward_pts.reserve(n / 2 + 16);
    std::size_t side_hits = 0;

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

      const double x_base = laser_x_offset_ + r * std::cos(angle);
      const double y_base = laser_y_offset_ + r * std::sin(angle);

      if (x_base > 0.0 && std::hypot(x_base, y_base) <= ftg_max_range_ + 0.6) {
        forward_pts.push_back(Point2D{x_base, y_base});
      }

      if (std::cos(angle) > 0.0 && x_base > 0.05 && std::abs(y_base) <= corridor_half_width_) {
        const double c = std::max(0.0, x_base - robot_front_x_);
        if (c <= max_check_dist_) {
          front_clearances.push_back(c);
        }
      }

      // 绕行期间仅检查“障碍物所在那侧”，覆盖从车尾到车头前 0.30m
      if (overtake_side_ != 0 && x_base >= side_clear_x_min_ && x_base <= side_clear_x_max_) {
        if (overtake_side_ > 0 && y_base <= -side_clear_y_inner_ && y_base >= -side_clear_y_outer_) {
          ++side_hits;
        } else if (
          overtake_side_ < 0 && y_base >= side_clear_y_inner_ && y_base <= side_clear_y_outer_)
        {
          ++side_hits;
        }
      }
    }

    const auto k_count = static_cast<std::size_t>(min_cluster_points_);
    if (front_clearances.size() < k_count) {
      front_clearance = kInf;
    } else {
      const std::size_t kth_idx = k_count - 1;
      std::nth_element(
        front_clearances.begin(),
        front_clearances.begin() + static_cast<std::ptrdiff_t>(kth_idx),
        front_clearances.end());
      front_clearance = front_clearances[kth_idx];
    }

    obstacle_side_occupied = (side_hits >= k_count);
  }

  bool compute_goal_biased_ftg(
    const std::vector<Point2D> & pts,
    double front_clearance,
    double goal_angle,
    double & best_theta,
    double & best_clearance,
    bool & goal_blocked) const
  {
    const std::size_t num_bins =
      static_cast<std::size_t>(std::floor((2.0 * ftg_fov_half_rad_) / ftg_angle_step_rad_)) + 1;
    std::vector<double> clear_dists(num_bins, ftg_max_range_);
    std::vector<double> angles(num_bins, 0.0);

    for (std::size_t k = 0; k < num_bins; ++k) {
      const double theta = -ftg_fov_half_rad_ + static_cast<double>(k) * ftg_angle_step_rad_;
      angles[k] = theta;
      const double ct = std::cos(theta);
      const double st = std::sin(theta);

      double min_d = ftg_max_range_;
      for (const auto & p : pts) {
        const double s = p.x * ct + p.y * st;
        if (s <= 0.0) {
          continue;
        }
        const double d_lat = std::abs(-p.x * st + p.y * ct);
        if (d_lat < ftg_inflation_radius_) {
          const double d_free = std::max(0.0, s - robot_front_x_);
          if (d_free < min_d) {
            min_d = d_free;
          }
        }
      }
      clear_dists[k] = min_d;
    }

    // 检查朝向 goal_angle ±6° 方向是否仍被障碍挡住，防止提前切回 CRUISE 震荡
    goal_blocked = false;
    if (std::abs(goal_angle) <= ftg_fov_half_rad_) {
      const double raw_idx = (goal_angle + ftg_fov_half_rad_) / ftg_angle_step_rad_;
      const auto center_idx = static_cast<std::ptrdiff_t>(std::llround(raw_idx));
      const std::ptrdiff_t lo = std::max<std::ptrdiff_t>(0, center_idx - 3);
      const std::ptrdiff_t hi = std::min<std::ptrdiff_t>(
        static_cast<std::ptrdiff_t>(num_bins) - 1, center_idx + 3);
      for (std::ptrdiff_t k = lo; k <= hi; ++k) {
        if (clear_dists[static_cast<std::size_t>(k)] < overtake_goal_clear_dist_) {
          goal_blocked = true;
          break;
        }
      }
    }

    // 动态豁口门槛：保证正前方障碍立刻被掩码，同时近距逃生口不被货架墙误封
    double effective_gap_min_dist = ftg_gap_min_dist_;
    if (std::isfinite(front_clearance)) {
      effective_gap_min_dist = std::clamp(
        front_clearance + ftg_gap_front_margin_,
        ftg_gap_min_floor_,
        ftg_gap_max_ceil_);
    }

    const auto min_bins = static_cast<std::size_t>(ftg_min_gap_bins_);
    bool found_gap = false;
    double best_score = -1e9;
    double chosen_theta = 0.0;
    double chosen_clear = 0.0;

    std::size_t i = 0;
    while (i < num_bins) {
      if (clear_dists[i] < effective_gap_min_dist) {
        ++i;
        continue;
      }

      const std::size_t start = i;
      while (i < num_bins && clear_dists[i] >= effective_gap_min_dist) {
        ++i;
      }
      const std::size_t end = i - 1;
      const std::size_t width = end - start + 1;
      if (width < min_bins) {
        continue;
      }

      found_gap = true;
      for (std::size_t k = start; k <= end; ++k) {
        const double theta = angles[k];
        const double edge_bins = static_cast<double>(std::min(k - start, end - k));
        const double edge_norm = std::min(edge_bins / 6.0, 1.0);
        const double depth_norm = clear_dists[k] / ftg_max_range_;
        const double goal_term = std::cos(theta - goal_angle);
        const double smooth_term = std::abs(theta - prev_steer_angle_) / kPi;

        double side_bonus = 0.0;
        if (overtake_side_ != 0) {
          if ((overtake_side_ > 0 && theta >= 0.0) || (overtake_side_ < 0 && theta <= 0.0)) {
            side_bonus = ftg_w_side_;
          }
        }

        const double score =
          ftg_w_depth_ * depth_norm +
          ftg_w_goal_ * goal_term +
          ftg_w_edge_ * edge_norm -
          ftg_w_smooth_ * smooth_term +
          side_bonus;

        if (score > best_score) {
          best_score = score;
          chosen_theta = theta;
          chosen_clear = clear_dists[k];
        }
      }
    }

    if (!found_gap) {
      return false;
    }

    best_theta = chosen_theta;
    best_clearance = chosen_clear;
    return true;
  }

  void tick_loop()
  {
    const rclcpp::Time now = this->now();
    const bool scan_ok = has_scan_ && latest_scan_ &&
      (safe_elapsed_sec(now, last_scan_time_) <= scan_timeout_sec_);
    const bool pp_ok = has_pp_cmd_ &&
      (safe_elapsed_sec(now, last_pp_cmd_time_) <= pp_cmd_timeout_sec_);

    ctx_->pp_cmd = pp_ok ? latest_pp_cmd_ : geometry_msgs::msg::Twist();
    ctx_->follow_cmd = geometry_msgs::msg::Twist();
    ctx_->ftg_cmd = geometry_msgs::msg::Twist();
    ctx_->emergency_stop = false;
    ctx_->can_overtake = false;
    ctx_->should_follow = false;

    bool goal_blocked_log = false;
    bool side_occ_log = false;

    if (!scan_ok) {
      ctx_->emergency_stop = true;
      overtake_side_ = 0;
      in_overtake_ = false;
      in_follow_ = false;
      prev_steer_angle_ = 0.0;
    } else {
      std::vector<Point2D> forward_pts;
      double front_clearance = kInf;
      bool side_occupied = false;
      extract_scan_geometry(*latest_scan_, forward_pts, front_clearance, side_occupied);

      const double goal_angle = compute_goal_angle();
      ctx_->front_clearance = front_clearance;
      ctx_->goal_angle = goal_angle;
      side_occ_log = side_occupied;

      double best_theta = 0.0;
      double best_clear = 0.0;
      bool goal_blocked = false;
      const bool ftg_has_gap = compute_goal_biased_ftg(
        forward_pts, front_clearance, goal_angle, best_theta, best_clear, goal_blocked);
      goal_blocked_log = goal_blocked;

      const double vx_pp = ctx_->pp_cmd.linear.x;
      const double wz_pp = ctx_->pp_cmd.angular.z;
      const double v_closing = std::max(std::max(0.0, vx_pp), guard_v_rel_);
      double min_ittc = 99.0;
      if (std::isfinite(front_clearance) && v_closing > 0.01) {
        min_ittc = (front_clearance <= 0.0) ? 0.0 : std::min(front_clearance / v_closing, 99.0);
      }
      ctx_->min_ittc = min_ittc;

      const double dynamic_ittc =
        (std::isfinite(front_clearance) && guard_v_rel_ >= bt_dynamic_vrel_thresh_) ?
        std::max(0.0, front_clearance) / guard_v_rel_ : 99.0;

      // 防止 pure_pursuit 恐慌进入原地对齐 (vx_pp=0) 时 BT 误交出绕行控制权
      const bool active_intent =
        (vx_pp > 0.01) ||
        ((in_overtake_ || (front_clearance <= bt_estop_dist_ && goal_blocked)) &&
        std::abs(wz_pp) > 0.01);

      const bool hard_estop =
        guard_estop_active_ ||
        (active_intent && (front_clearance <= bt_hard_estop_dist_)) ||
        (active_intent && (dynamic_ittc <= bt_estop_ittc_));

      const bool close_no_gap =
        active_intent && (front_clearance <= bt_estop_dist_) && !ftg_has_gap;

      ctx_->emergency_stop = hard_estop || close_no_gap;

      if (ctx_->emergency_stop) {
        in_overtake_ = false;
        in_follow_ = false;
        overtake_side_ = 0;
        prev_steer_angle_ = 0.0;
      } else if (active_intent) {
        const bool trigger_overtake =
          (front_clearance <= overtake_trigger_dist_) ||
          (front_clearance <= bt_estop_dist_ && goal_blocked);
        const double held_sec = in_overtake_ ? safe_elapsed_sec(now, overtake_enter_time_) : 0.0;
        const bool keep_overtake =
          in_overtake_ &&
          ((front_clearance <= overtake_release_dist_) ||
          goal_blocked ||
          side_occupied ||
          (held_sec < min_overtake_hold_sec_));

        if ((trigger_overtake || keep_overtake) && ftg_has_gap) {
          if (!in_overtake_) {
            in_overtake_ = true;
            overtake_enter_time_ = now;
            overtake_side_ = (best_theta >= 0.0) ? 1 : -1;
          }

          // 侧边仍紧贴障碍且前方已打开时，禁止向障碍物侧回拉切角
          if (side_occupied && front_clearance > overtake_trigger_dist_) {
            if (overtake_side_ > 0 && best_theta < 0.0) {
              best_theta = 0.0;
            } else if (overtake_side_ < 0 && best_theta > 0.0) {
              best_theta = 0.0;
            }
          }

          prev_steer_angle_ = best_theta;
          ctx_->ftg_best_theta = best_theta;
          ctx_->ftg_best_clearance = best_clear;
          ctx_->can_overtake = true;
          in_follow_ = false;

          const double abs_theta = std::abs(best_theta);
          double vx_ftg = 0.0;
          if (
            (front_clearance <= bt_estop_dist_) ||
            (abs_theta > ftg_pivot_angle_rad_) ||
            (front_clearance < ftg_close_pivot_dist_ && abs_theta > ftg_close_pivot_angle_rad_))
          {
            // 近距或大偏角先原地转向脱困，再前进绕过
            vx_ftg = 0.0;
          } else if (abs_theta > 0.26 || front_clearance < 0.65) {
            vx_ftg = 0.08;
          } else {
            vx_ftg = std::clamp(ftg_max_vel_ * std::cos(best_theta), ftg_min_vel_, ftg_max_vel_);
          }

          const double wz_ftg = std::clamp(ftg_steer_gain_ * best_theta, -ftg_max_wz_, ftg_max_wz_);
          ctx_->ftg_cmd.linear.x = vx_ftg;
          ctx_->ftg_cmd.angular.z = wz_ftg;
        } else {
          in_overtake_ = false;
          overtake_side_ = 0;
          prev_steer_angle_ = 0.0;

          if (vx_pp > 0.01) {
            const bool trigger_follow = (front_clearance <= follow_trigger_dist_);
            const bool keep_follow = in_follow_ && (front_clearance <= follow_release_dist_);
            if (trigger_follow || keep_follow) {
              in_follow_ = true;
              ctx_->should_follow = true;

              double vx_follow = 0.0;
              if (front_clearance > follow_stop_dist_) {
                const double target_v =
                  std::isfinite(front_clearance) ?
                  follow_k_dist_ * (front_clearance - follow_target_dist_) :
                  follow_max_vel_;
                vx_follow = std::clamp(target_v, 0.0, std::min(vx_pp, follow_max_vel_));
              }
              const double scale = (vx_pp > 1e-3) ? (vx_follow / vx_pp) : 0.0;
              ctx_->follow_cmd.linear.x = vx_follow;
              ctx_->follow_cmd.angular.z = wz_pp * scale;
            } else {
              in_follow_ = false;
            }
          } else {
            in_follow_ = false;
          }
        }
      } else {
        in_overtake_ = false;
        in_follow_ = false;
        overtake_side_ = 0;
        prev_steer_angle_ = 0.0;
      }
    }

    const auto status = tree_.tickOnce();
    (void)status;

    std::string bt_state = "UNKNOWN";
    const bool got_state = blackboard_->get<std::string>("bt_state", bt_state);
    if (!got_state) {
      bt_state = "UNKNOWN";
    }

    cmd_pub_->publish(ctx_->out_cmd);

    std_msgs::msg::String state_msg;
    state_msg.data = bt_state;
    state_pub_->publish(state_msg);

    std_msgs::msg::Float32 ftg_msg;
    ftg_msg.data = static_cast<float>(ctx_->ftg_best_theta * 180.0 / kPi);
    ftg_angle_pub_->publish(ftg_msg);

    std_msgs::msg::Float32 goal_msg;
    goal_msg.data = static_cast<float>(ctx_->goal_angle * 180.0 / kPi);
    goal_angle_pub_->publish(goal_msg);

    if (bt_state != prev_bt_state_) {
      RCLCPP_INFO(
        this->get_logger(),
        "BT state: %s -> %s (clr=%.2fm, iTTC=%.2fs, goal=%.1fdeg, ftg=%.1fdeg, "
        "side=%d, gblk=%d, socc=%d, v=[%.2f,%.2f])",
        prev_bt_state_.c_str(), bt_state.c_str(),
        std::min(ctx_->front_clearance, 99.0), ctx_->min_ittc,
        ctx_->goal_angle * 180.0 / kPi, ctx_->ftg_best_theta * 180.0 / kPi,
        overtake_side_, goal_blocked_log ? 1 : 0, side_occ_log ? 1 : 0,
        ctx_->out_cmd.linear.x, ctx_->out_cmd.angular.z);
      prev_bt_state_ = bt_state;
    }
  }

  std::string scan_topic_;
  std::string plan_topic_;
  std::string pp_cmd_topic_;
  std::string cmd_out_topic_;
  std::string map_frame_;
  std::string base_frame_;
  std::string bt_xml_path_;

  double robot_front_x_{0.25};
  double corridor_half_width_{0.26};
  double laser_x_offset_{0.18};
  double laser_y_offset_{0.0};
  double laser_yaw_offset_{0.0};
  double min_valid_range_{0.22};
  double max_check_dist_{3.5};
  int64_t min_cluster_points_{2};

  double bt_hard_estop_dist_{0.20};
  double bt_estop_dist_{0.28};
  double bt_estop_ittc_{0.90};
  double bt_dynamic_vrel_thresh_{0.12};

  double overtake_trigger_dist_{1.50};
  double overtake_release_dist_{1.85};
  double overtake_goal_clear_dist_{1.25};
  double min_overtake_hold_sec_{0.80};
  double side_clear_x_min_{-0.35};
  double side_clear_x_max_{0.55};
  double side_clear_y_inner_{0.16};
  double side_clear_y_outer_{0.65};

  double follow_trigger_dist_{1.80};
  double follow_release_dist_{2.10};
  double follow_target_dist_{0.85};
  double follow_stop_dist_{0.45};
  double follow_k_dist_{0.60};
  double follow_max_vel_{0.30};

  double goal_lookahead_dist_{1.20};
  double ftg_fov_half_rad_{95.0 * kPi / 180.0};
  double ftg_angle_step_rad_{2.0 * kPi / 180.0};
  double ftg_inflation_radius_{0.30};
  double ftg_max_range_{3.0};
  double ftg_gap_min_dist_{1.05};
  double ftg_gap_min_floor_{0.55};
  double ftg_gap_max_ceil_{1.75};
  double ftg_gap_front_margin_{0.30};
  int64_t ftg_min_gap_bins_{2};

  double ftg_min_vel_{0.10};
  double ftg_max_vel_{0.22};
  double ftg_steer_gain_{2.40};
  double ftg_max_wz_{1.00};
  double ftg_pivot_angle_rad_{0.50};
  double ftg_close_pivot_dist_{0.75};
  double ftg_close_pivot_angle_rad_{0.24};

  double ftg_w_depth_{0.55};
  double ftg_w_goal_{0.55};
  double ftg_w_smooth_{0.45};
  double ftg_w_edge_{0.85};
  double ftg_w_side_{0.65};

  double scan_timeout_sec_{0.5};
  double pp_cmd_timeout_sec_{0.5};

  std::shared_ptr<BtContext> ctx_;
  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr blackboard_;
  BT::Tree tree_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Time last_scan_time_;
  rclcpp::Time last_pp_cmd_time_;
  rclcpp::Time overtake_enter_time_;
  bool has_scan_{false};
  bool has_pp_cmd_{false};
  bool guard_estop_active_{false};
  double guard_v_rel_{0.0};

  bool in_overtake_{false};
  bool in_follow_{false};
  int overtake_side_{0};
  double prev_steer_angle_{0.0};
  std::string prev_bt_state_{"INIT"};

  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  nav_msgs::msg::Path::SharedPtr latest_plan_;
  geometry_msgs::msg::Twist latest_pp_cmd_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr pp_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr vrel_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ftg_angle_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr goal_angle_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BehaviorBtNode>());
  rclcpp::shutdown();
  return 0;
}

