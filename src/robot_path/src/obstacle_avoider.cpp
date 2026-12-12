#include <cmath>
#include <memory>
#include <sstream>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

// ОДНА ПЕРЕШКОДА: ДІАПАЗОН КУТІВ І НАЙМЕНША ВІДСТАНЬ
struct Obstacle
{
  int start_angle;      // ГРАДУСИ, ВІД -179 ДО 180
  int end_angle;
  double min_distance;  // МЕТРИ
};

class ObstacleAvoider : public rclcpp::Node
{
public:
  ObstacleAvoider() : Node("obstacle_avoider")
  {
    // ПОРІГ: ВСЕ, ЩО БЛИЖЧЕ, ВВАЖАЄТЬСЯ ПЕРЕШКОДОЮ
    threshold_ = declare_parameter("threshold", 1.0);

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&ObstacleAvoider::scanCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Obstacle avoider started, threshold %.2f m", threshold_);
  }

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    // ПЕРЕКЛАДАЄМО ДАНІ ЛІДАРА У ФОРМАТ СТАТТІ: КУТИ ВІД -179 ДО 180
    // dist[i] ЦЕ ВІДСТАНЬ ПІД КУТОМ (i - 179) ГРАДУСІВ
    std::vector<double> dist(360);
    for (int i = 0; i < 360; ++i) {
      int angle = i - 179;
      int lidar_index = (angle + 360) % 360;
      double r = msg->ranges[lidar_index];

      // inf АБО nan ОЗНАЧАЄ ЩО НІЧОГО НЕ ВИДНО
      if (!std::isfinite(r)) {
        r = msg->range_max;
      }
      dist[i] = r;
    }

    std::vector<Obstacle> obstacles = findObstacles(dist);

    // ВИВОДИМО НЕ ЧАСТІШЕ НІЖ РАЗ НА СЕКУНДУ
    std::ostringstream out;
    out << obstacles.size() << " obstacle(s):";
    for (const auto & o : obstacles) {
      out << " [" << o.start_angle << ".." << o.end_angle
          << " deg, " << o.min_distance << " m]";
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "%s", out.str().c_str());
  }

  // ШУКАЄМО НЕПЕРЕРВНІ ДІЛЯНКИ, ДЕ ВІДСТАНЬ МЕНША ЗА ПОРІГ
  std::vector<Obstacle> findObstacles(const std::vector<double> & dist)
  {
    std::vector<Obstacle> result;
    bool inside = false;
    Obstacle current{};

    for (int i = 0; i < 360; ++i) {
      int angle = i - 179;
      bool close = dist[i] < threshold_;

      if (close && !inside) {
        // ПОЧАЛАСЬ НОВА ПЕРЕШКОДА
        inside = true;
        current.start_angle = angle;
        current.end_angle = angle;
        current.min_distance = dist[i];
      } else if (close && inside) {
        // ПРОДОВЖУЄТЬСЯ ТА САМА ПЕРЕШКОДА
        current.end_angle = angle;
        current.min_distance = std::min(current.min_distance, dist[i]);
      } else if (!close && inside) {
        // ПЕРЕШКОДА ЗАКІНЧИЛАСЬ
        inside = false;
        result.push_back(current);
      }
    }
    if (inside) {
      result.push_back(current);
    }

    // ПЕРЕШКОДА ПОЗАДУ МОЖЕ ПЕРЕТИНАТИ МЕЖУ 180 / -179
    // ТОДІ ВОНА РОЗРІЗАНА НАДВОЄ, І ЇЇ ТРЕБА ЗКЛЕЇТИ
    if (result.size() >= 2 &&
      result.front().start_angle == -179 &&
      result.back().end_angle == 180)
    {
      result.back().end_angle = result.front().end_angle;
      result.back().min_distance =
        std::min(result.back().min_distance, result.front().min_distance);
      result.erase(result.begin());
    }

    return result;
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  double threshold_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleAvoider>());
  rclcpp::shutdown();
  return 0;
}