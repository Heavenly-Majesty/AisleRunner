#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"

using namespace std::chrono_literals;

namespace amr_controller {

struct Pose2D {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

inline double yawFromQuaternion(const geometry_msgs::msg::Quaternion &q) {
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

class PurePursuitController : public rclcpp::Node {
public:
  PurePursuitController() : Node("amr_pure_pursuit_controller") {
    this->declare_parameter<std::string>("base_frame", "base_footprint");
    this->declare_parameter<std::string>("plan_topic", "/plan");
    this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    this->declare_parameter<double>("control_frequency", 25.0);

    // 针对室内 S 弯优化的前视距离与动力学参数
    this->declare_parameter<double>("min_lookahead_dist", 0.28);
    this->declare_parameter<double>("max_lookahead_dist", 0.75);
    this->declare_parameter<double>("lookahead_speed_gain", 0.45);
    this->declare_parameter<double>("goal_tolerance", 0.12);

    this->declare_parameter<double>("max_linear_vel", 0.55);
    this->declare_parameter<double>("min_linear_vel", 0.12);
    this->declare_parameter<double>("max_angular_vel", 1.20);
    this->declare_parameter<double>("max_lateral_accel", 0.35);
    this->declare_parameter<double>("max_linear_accel", 0.50);
    this->declare_parameter<double>("max_linear_decel", 0.90);

    loadParameters();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        plan_topic_, rclcpp::QoS(1).transient_local().reliable(),
        [this](const nav_msgs::msg::Path::SharedPtr msg) { onPathReceived(msg); });

    cmd_vel_pub_ =
        this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
    lookahead_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
        "/pure_pursuit/lookahead_point", 10);

    const auto period = std::chrono::duration<double>(1.0 / control_freq_);
    control_timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() { controlLoop(); });

    RCLCPP_INFO(this->get_logger(),
                "Pure Pursuit Controller ready (freq=%.1fHz, max_v=%.2fm/s)",
                control_freq_, max_linear_vel_);
  }

private:
  void loadParameters() {
    base_frame_ = this->get_parameter("base_frame").as_string();
    plan_topic_ = this->get_parameter("plan_topic").as_string();
    cmd_vel_topic_ = this->get_parameter("cmd_vel_topic").as_string();
    control_freq_ = this->get_parameter("control_frequency").as_double();

    min_ld_ = this->get_parameter("min_lookahead_dist").as_double();
    max_ld_ = this->get_parameter("max_lookahead_dist").as_double();
    ld_gain_ = this->get_parameter("lookahead_speed_gain").as_double();
    goal_tolerance_ = this->get_parameter("goal_tolerance").as_double();

    max_linear_vel_ = this->get_parameter("max_linear_vel").as_double();
    min_linear_vel_ = this->get_parameter("min_linear_vel").as_double();
    max_angular_vel_ = this->get_parameter("max_angular_vel").as_double();
    max_lateral_accel_ = this->get_parameter("max_lateral_accel").as_double();
    max_linear_accel_ = this->get_parameter("max_linear_accel").as_double();
    max_linear_decel_ = this->get_parameter("max_linear_decel").as_double();
  }

  void onPathReceived(const nav_msgs::msg::Path::SharedPtr &msg) {
    if (msg->poses.empty()) {
      RCLCPP_WARN(this->get_logger(), "Received empty path, stopping robot.");
      current_path_.reset();
      publishZeroVelocity();
      return;
    }
    if (current_path_.has_value() &&
        current_path_->poses.size() == msg->poses.size() &&
        current_path_->header.frame_id == msg->header.frame_id) {
      const auto &s1 = current_path_->poses.front().pose.position;
      const auto &s2 = msg->poses.front().pose.position;
      const auto &e1 = current_path_->poses.back().pose.position;
      const auto &e2 = msg->poses.back().pose.position;
      if (std::hypot(s1.x - s2.x, s1.y - s2.y) < 1e-3 &&
          std::hypot(e1.x - e2.x, e1.y - e2.y) < 1e-3) {
        return;
      }
    }
    current_path_ = *msg;
    closest_idx_ = 0;
    goal_reached_ = false;
    aligning_heading_ = false;
    RCLCPP_INFO(this->get_logger(),
                "New path received: %zu waypoints in frame '%s'",
                current_path_->poses.size(),
                current_path_->header.frame_id.c_str());
  }

  std::optional<Pose2D> getRobotPose(const std::string &target_frame) {
    try {
      const auto tf = tf_buffer_->lookupTransform(
          target_frame, base_frame_, tf2::TimePointZero, 50ms);
      Pose2D pose;
      pose.x = tf.transform.translation.x;
      pose.y = tf.transform.translation.y;
      pose.yaw = yawFromQuaternion(tf.transform.rotation);
      return pose;
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "TF lookup (%s -> %s) failed: %s",
                           target_frame.c_str(), base_frame_.c_str(), ex.what());
      return std::nullopt;
    }
  }

  void controlLoop() {
    if (!current_path_.has_value() || goal_reached_) {
      return;
    }

    const auto &poses = current_path_->poses;
    const std::string &path_frame = current_path_->header.frame_id;
    const auto robot_pose_opt = getRobotPose(path_frame);
    if (!robot_pose_opt.has_value()) {
      publishZeroVelocity();
      return;
    }
    const Pose2D robot = *robot_pose_opt;

    // 1. 终点到达判定
    const auto &goal_pt = poses.back().pose.position;
    const double dist_to_goal = std::hypot(goal_pt.x - robot.x, goal_pt.y - robot.y);
    if (dist_to_goal <= goal_tolerance_) {
      goal_reached_ = true;
      publishZeroVelocity();
      RCLCPP_INFO(this->get_logger(), "Goal reached! Final position error: %.3f m",
                  dist_to_goal);
      return;
    }

    // 2. 局部单调前向搜索最近点（限制窗口为 +15，防止跨弯跳变）
    double min_dist_sq = std::numeric_limits<double>::max();
    const size_t search_end = std::min(poses.size(), closest_idx_ + 15);
    for (size_t i = closest_idx_; i < search_end; ++i) {
      const double dx = poses[i].pose.position.x - robot.x;
      const double dy = poses[i].pose.position.y - robot.y;
      const double d_sq = dx * dx + dy * dy;
      if (d_sq < min_dist_sq) {
        min_dist_sq = d_sq;
        closest_idx_ = i;
      }
    }

    // 3. 计算速度自适应前视距离，并定位前视目标点索引
    const double lookahead_dist =
        std::clamp(min_ld_ + ld_gain_ * std::abs(last_linear_vel_), min_ld_, max_ld_);

    size_t target_idx = poses.size() - 1;
    for (size_t i = closest_idx_; i < poses.size(); ++i) {
      const double dx = poses[i].pose.position.x - robot.x;
      const double dy = poses[i].pose.position.y - robot.y;
      if (std::hypot(dx, dy) >= lookahead_dist) {
        target_idx = i;
        break;
      }
    }
    const geometry_msgs::msg::Point &target_pt = poses[target_idx].pose.position;
    publishLookaheadMarker(target_pt, path_frame);

    // 4. 转换前视点至车体坐标系 (base_footprint)
    const double dx = target_pt.x - robot.x;
    const double dy = target_pt.y - robot.y;
    const double cos_yaw = std::cos(robot.yaw);
    const double sin_yaw = std::sin(robot.yaw);

    const double local_x = cos_yaw * dx + sin_yaw * dy;
    const double local_y = -sin_yaw * dx + cos_yaw * dy;
    const double chord_sq = local_x * local_x + local_y * local_y;

    if (chord_sq < 1e-6) {
      publishZeroVelocity();
      return;
    }

    // 5. 带迟滞（Schmitt Trigger）的大航向角原地对准，消除零点左右震荡
    const double heading_err = std::atan2(local_y, local_x);
    constexpr double kAlignEnterRad = 1.83;  // > 105 度进入原地对准
    constexpr double kAlignExitRad = 1.15;   // < 66 度退出原地对准
    if (std::abs(heading_err) > kAlignEnterRad) {
      aligning_heading_ = true;
    } else if (std::abs(heading_err) < kAlignExitRad) {
      aligning_heading_ = false;
    }

    if (aligning_heading_) {
      const double spin_w =
          std::clamp(1.4 * heading_err, -max_angular_vel_, max_angular_vel_);
      publishCommand(0.0, spin_w);
      return;
    }

    // 6. Pure Pursuit 跟踪曲率与前视视界内最大曲率预测（弯前预减速）
    const double curvature = (2.0 * local_y) / chord_sq;
    double peak_curvature = std::abs(curvature);
    for (size_t k = closest_idx_ + 1; k <= target_idx; ++k) {
      const double kx = poses[k].pose.position.x - robot.x;
      const double ky = poses[k].pose.position.y - robot.y;
      const double lx = cos_yaw * kx + sin_yaw * ky;
      const double ly = -sin_yaw * kx + cos_yaw * ky;
      const double d2 = lx * lx + ly * ly;
      if (lx > 0.05 && d2 > 0.04) {
        peak_curvature = std::max(peak_curvature, std::abs((2.0 * ly) / d2));
      }
    }

    // (a) 基于前视最大曲率的弯前动态限速
    double target_v = max_linear_vel_;
    if (peak_curvature > 1e-3) {
      const double v_curve = std::sqrt(max_lateral_accel_ / peak_curvature);
      target_v = std::min(target_v, v_curve);
    }

    // (b) 终点平滑减速斜坡
    constexpr double kDecelHorizon = 0.8;
    if (dist_to_goal < kDecelHorizon) {
      const double v_approach = max_linear_vel_ * (dist_to_goal / kDecelHorizon);
      target_v = std::min(target_v, std::max(min_linear_vel_, v_approach));
    }
    target_v = std::clamp(target_v, min_linear_vel_, max_linear_vel_);

    // (c) 线性加减速限幅
    const double dt = 1.0 / control_freq_;
    if (target_v > last_linear_vel_) {
      target_v = std::min(target_v, last_linear_vel_ + max_linear_accel_ * dt);
    } else {
      target_v = std::max(target_v, last_linear_vel_ - max_linear_decel_ * dt);
    }

    // (d) 角速度饱和与曲率保持缩放
    double target_w = target_v * curvature;
    if (std::abs(target_w) > max_angular_vel_) {
      target_w = std::copysign(max_angular_vel_, target_w);
      target_v = std::abs(target_w) / std::abs(curvature);
    }

    publishCommand(target_v, target_w);
  }

  void publishCommand(double linear_x, double angular_z) {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = linear_x;
    cmd.angular.z = angular_z;
    cmd_vel_pub_->publish(cmd);
    last_linear_vel_ = linear_x;
  }

  void publishZeroVelocity() {
    publishCommand(0.0, 0.0);
  }

  void publishLookaheadMarker(const geometry_msgs::msg::Point &pt,
                              const std::string &frame_id) {
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = this->get_clock()->now();
    marker.header.frame_id = frame_id;
    marker.ns = "pure_pursuit";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position = pt;
    marker.pose.position.z = 0.08;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.14;
    marker.scale.y = 0.14;
    marker.scale.z = 0.14;
    marker.color.r = 1.0f;
    marker.color.g = 0.85f;
    marker.color.b = 0.0f;
    marker.color.a = 1.0f;
    lookahead_pub_->publish(marker);
  }

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr lookahead_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  std::optional<nav_msgs::msg::Path> current_path_;
  size_t closest_idx_{0};
  bool goal_reached_{false};
  bool aligning_heading_{false};
  double last_linear_vel_{0.0};

  std::string base_frame_;
  std::string plan_topic_;
  std::string cmd_vel_topic_;
  double control_freq_{25.0};
  double min_ld_{0.28};
  double max_ld_{0.75};
  double ld_gain_{0.45};
  double goal_tolerance_{0.12};
  double max_linear_vel_{0.55};
  double min_linear_vel_{0.12};
  double max_angular_vel_{1.20};
  double max_lateral_accel_{0.35};
  double max_linear_accel_{0.50};
  double max_linear_decel_{0.90};
};

}  // namespace amr_controller

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<amr_controller::PurePursuitController>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
