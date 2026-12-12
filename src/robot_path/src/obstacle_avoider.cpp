#include <algorithm>
#include <cmath>
#include <limits>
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

// ПРИВОДИТЬ КУТ ДО ДІАПАЗОНУ ВІД -180 ДО 180 ГРАДУСІВ
double normalizeAngle(double a)
{
  while (a > 180.0) {
    a -= 360.0;
  }
  while (a <= -180.0) {
    a += 360.0;
  }
  return a;
}

// НАЙКОРОТША РІЗНИЦЯ МІЖ ДВОМА КУТАМИ, ВІД 0 ДО 180 ГРАДУСІВ
double angleDiff(double a, double b)
{
  return std::fabs(normalizeAngle(a - b));
}

double degToRad(double deg) {return deg * M_PI / 180.0;}
double radToDeg(double rad) {return rad * 180.0 / M_PI;}

class ObstacleAvoider : public rclcpp::Node
{
public:
  ObstacleAvoider() : Node("obstacle_avoider")
  {
    // ПАРАМЕТРИ АЛГОРИТМУ, ТАБЛИЦЯ 2 У СТАТТІ
    threshold_ = declare_parameter("threshold", 1.0);       // МЕТРИ
    gamma_ = declare_parameter("gamma", 6.36);
    robot_radius_ = declare_parameter("robot_radius", 0.1); // МЕТРИ
    goal_angle_ = declare_parameter("goal_angle", 0.0);     // ГРАДУСИ

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&ObstacleAvoider::scanCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Obstacle avoider started, threshold %.2f m", threshold_);
  }

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    // КРОК 1: ДАНІ ЛІДАРА У ФОРМАТІ СТАТТІ, КУТИ ВІД -179 ДО 180
    // dist[i] ЦЕ ВІДСТАНЬ ПІД КУТОМ (i - 179) ГРАДУСІВ
    std::vector<double> dist(360);
    for (int i = 0; i < 360; ++i) {
      int angle = i - 179;
      int lidar_index = (angle + 360) % 360;
      double r = msg->ranges[lidar_index];
      if (!std::isfinite(r)) {
        r = msg->range_max;
      }
      dist[i] = r;
    }

    // КРОК 2: ПЕРЕШКОДИ
    std::vector<Obstacle> obstacles = findObstacles(dist);

    // КРОКИ 3, 4, 5: БЕЗПЕЧНИЙ КУТ
    double safe_angle = computeSafeAngle(obstacles, msg->range_max);

      // ВИВОДИМО БЕЗПЕЧНИЙ КУТ І СПИСОК ПЕРЕШКОД, ЩОБ ПЕРЕВІРЯТИ РЕЗУЛЬТАТ
    std::ostringstream out;
    out << "Safe direction: " << safe_angle << " deg | obstacles:";
    for (const auto & o : obstacles) {
      out << " [" << o.start_angle << ".." << o.end_angle
          << " deg, " << o.min_distance << " m]";
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "%s", out.str().c_str());
  }
  
  // КРОК 2: ШУКАЄМО НЕПЕРЕРВНІ ДІЛЯНКИ, ДЕ ВІДСТАНЬ МЕНША ЗА ПОРІГ
  std::vector<Obstacle> findObstacles(const std::vector<double> & dist)
  {
    std::vector<Obstacle> result;
    bool inside = false;
    Obstacle current{};

    for (int i = 0; i < 360; ++i) {
      int angle = i - 179;
      bool close = dist[i] < threshold_;

      if (close && !inside) {
        inside = true;
        current.start_angle = angle;
        current.end_angle = angle;
        current.min_distance = dist[i];
      } else if (close && inside) {
        current.end_angle = angle;
        current.min_distance = std::min(current.min_distance, dist[i]);
      } else if (!close && inside) {
        inside = false;
        result.push_back(current);
      }
    }
    if (inside) {
      result.push_back(current);
    }

    // ЗКЛЕЮЄМО ПЕРЕШКОДУ, ЯКА ПЕРЕТИНАЄ МЕЖУ 180 / -179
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

  // КРОКИ 3, 4, 5: LAPLACE APFM
  double computeSafeAngle(const std::vector<Obstacle> & obstacles, double d_max)
  {
    // КРОК 3: ЦЕНТР, ПІВШИРИНА І АМПЛІТУДА КОЖНОЇ ПЕРЕШКОДИ
    std::vector<double> centers;     // ТЕТА K, ГРАДУСИ
    std::vector<double> sigmas;      // СИГМА K, ГРАДУСИ
    std::vector<double> amplitudes;  // A K

    for (const auto & o : obstacles) {
      // ШИРИНА З УРАХУВАННЯМ ПЕРЕХОДУ ЧЕРЕЗ 180, КРАЙНІ ПРОМЕНІ ТЕЖ РАХУЮТЬСЯ
      double width = o.end_angle - o.start_angle;
      if (width < 0) {
        width += 360.0;
      }
      double center = normalizeAngle(o.start_angle + width / 2.0);
      double half = (width + 1.0) / 2.0;

      // РОЗШИРЕННЯ ПЕРЕШКОДИ НА РАДІУС РОБОТА
      double d = o.min_distance;
      if (half < 89.0) {
        half = radToDeg(std::atan2(d * std::tan(degToRad(half)) + robot_radius_, d));
      }

      // ФОРМУЛА 5
      double amplitude = (d_max - d) * std::exp(std::sqrt(2.0));

      centers.push_back(center);
      sigmas.push_back(half);
      amplitudes.push_back(amplitude);
    }

    // КРОКИ 4 І 5: ПЕРЕБИРАЄМО ВСІ КУТИ І ШУКАЄМО МІНІМУМ ПОВНОГО ПОЛЯ
    double best_angle = goal_angle_;
    double best_value = std::numeric_limits<double>::max();

    for (int theta = -179; theta <= 180; ++theta) {
      // ФОРМУЛИ 4 І 6: ВІДШТОВХУВАЛЬНЕ ПОЛЕ
      double f_rep = 0.0;
      for (size_t k = 0; k < centers.size(); ++k) {
        f_rep += amplitudes[k] *
          std::exp(-std::sqrt(2.0) * angleDiff(centers[k], theta) / sigmas[k]);
      }

      // ФОРМУЛА 7: ПРИТЯГУВАЛЬНЕ ПОЛЕ, РІЗНИЦЯ КУТІВ У РАДІАНАХ
      double f_att = gamma_ * degToRad(angleDiff(goal_angle_, theta));

      // ФОРМУЛА 8: ПОВНЕ ПОЛЕ
      double f_total = f_att + f_rep;

      // ФОРМУЛА 9: ШУКАЄМО МІНІМУМ
      if (f_total < best_value) {
        best_value = f_total;
        best_angle = theta;
      }
    }

    return best_angle;
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  double threshold_;
  double gamma_;
  double robot_radius_;
  double goal_angle_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleAvoider>());
  rclcpp::shutdown();
  return 0;
}