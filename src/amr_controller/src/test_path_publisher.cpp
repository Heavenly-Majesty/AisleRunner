#include <chrono>
#include <cmath>
#include <memory>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class TestPathPublisher : public rclcpp::Node {
public:
  TestPathPublisher() : Node("test_path_publisher") {
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
        "/plan", rclcpp::QoS(1).transient_local().reliable());

    // 每秒持续发布一次，确保 Foxglove 随时刷新都能立即渲染出紫色路径
    timer_ = this->create_wall_timer(1s, [this]() { publishTestTrajectory(); });
  }

private:
  void addPoint(nav_msgs::msg::Path &path, double x, double y) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = 0.02;  // 抬高 2cm，避免被地面网格遮挡
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }

  void publishTestTrajectory() {
    nav_msgs::msg::Path path;
    path.header.stamp = this->get_clock()->now();
    path.header.frame_id = "odom";

    // 1. 下方无障碍通道 (y = -0.55) 安全 S 弯: x 从 -2.0 到 +0.20
    constexpr int kSeg1 = 60;
    for (int i = 0; i <= kSeg1; ++i) {
      const double t = static_cast<double>(i) / kSeg1;
      const double x = -2.0 + 2.20 * t;
      const double y = -0.55 + 0.12 * std::sin(2.0 * M_PI * t);
      addPoint(path, x, y);
    }

    // 2. 第一个 90° 左转弯
    constexpr int kArc1 = 20;
    for (int i = 1; i <= kArc1; ++i) {
      const double theta = -M_PI_2 + (M_PI_2 * i) / kArc1;
      addPoint(path, 0.20 + 0.35 * std::cos(theta), -0.20 + 0.35 * std::sin(theta));
    }

    // 3. 纵向无障碍通道 (x = +0.55)
    constexpr int kSeg2 = 15;
    for (int i = 1; i <= kSeg2; ++i) {
      const double t = static_cast<double>(i) / kSeg2;
      addPoint(path, 0.55, -0.20 + 0.40 * t);
    }

    // 4. 第二个 90° 左转弯
    constexpr int kArc2 = 20;
    for (int i = 1; i <= kArc2; ++i) {
      const double theta = (M_PI_2 * i) / kArc2;
      addPoint(path, 0.20 + 0.35 * std::cos(theta), 0.20 + 0.35 * std::sin(theta));
    }

    // 5. 上方无障碍通道 (y = +0.55) 直线段
    constexpr int kSeg3 = 50;
    for (int i = 1; i <= kSeg3; ++i) {
      const double t = static_cast<double>(i) / kSeg3;
      addPoint(path, 0.20 - 1.85 * t, 0.55);
    }

    path_pub_->publish(path);
    if (!logged_) {
      RCLCPP_INFO(this->get_logger(),
                  "Publishing corridor path (%zu points) at 1Hz in 'odom'.",
                  path.poses.size());
      logged_ = true;
    }
  }

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool logged_{false};
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TestPathPublisher>());
  rclcpp::shutdown();
  return 0;
}
