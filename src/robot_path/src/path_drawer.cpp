#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <cmath>

class PathDrawer : public rclcpp::Node
{
public:
  PathDrawer() : Node("path_drawer")
  {
    // ПІДПИСКА НА ПОЛОЖЕННЯ РОБОТА
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      std::bind(&PathDrawer::odomCallback, this, std::placeholders::_1));

    // ПУБЛІКАЦІЯ ШЛЯХУ ДЛЯ RVIZ
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/robot_path", 10);

    RCLCPP_INFO(get_logger(), "Path drawer started");
  }

private:
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = msg->header;
    pose.pose = msg->pose.pose;

    // МІНІМАЛЬНА ВІДСТАНЬ МІЖ ТОЧКАМИ ШЛЯХУ, МЕТРИ
    const double min_step = 0.01;

    // НЕ ДОДАЄМО ТОЧКУ, ЯКЩО РОБОТ ПРОЇХАВ МЕНШЕ min_step
    if (!path_.poses.empty()) {
      const auto & last = path_.poses.back().pose.position;
      double dx = pose.pose.position.x - last.x;
      double dy = pose.pose.position.y - last.y;
      if (std::hypot(dx, dy) < min_step) {
        return;
      }
    }

    path_.header.frame_id = msg->header.frame_id;
    path_.header.stamp = msg->header.stamp;
    path_.poses.push_back(pose);
    path_pub_->publish(path_);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  nav_msgs::msg::Path path_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PathDrawer>());
  rclcpp::shutdown();
  return 0;
}