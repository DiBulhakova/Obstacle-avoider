#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

using namespace std::chrono_literals;

// ОДНА ПЕРЕШКОДА: ДІАПАЗОН КУТІВ І НАЙМЕНША ВІДСТАНЬ
struct Obstacle
{
  int start_angle;      // ГРАДУСИ
  int end_angle;        // ГРАДУСИ
  double min_distance;  // МЕТРИ
};

// РЕЗУЛЬТАТ РОЗРАХУНКУ ПОЛІВ ДЛЯ ВСІХ 360 КУТІВ
struct FieldResult
{
  std::vector<double> f_rep;
  std::vector<double> f_att;
  std::vector<double> f_total;
  double safe_angle;
};

// ПРИВОДИТЬ КУТ ДО ДІАПАЗОНУ ВІД МІНУС 180 ДО 180 ГРАДУСІВ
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
    threshold_ = declare_parameter("threshold", 1.0);         // МЕТРИ
    gamma_ = declare_parameter("gamma", 6.36);
    robot_radius_ = declare_parameter("robot_radius", 0.1);   // МЕТРИ
    linear_speed_ = declare_parameter("linear_speed", 0.1);   // МЕТРИ ЗА СЕКУНДУ
    move_time_ = declare_parameter("move_time", 1.0);         // СЕКУНДИ

    // ЦІЛЬ У КООРДИНАТАХ ODOM, ТОБТО ВІДНОСНО МІСЦЯ СТАРТУ РОБОТА
    goal_x_ = declare_parameter("goal_x", 3.5);               // МЕТРИ ВПЕРЕД
    goal_y_ = declare_parameter("goal_y", 1.0);               // МЕТРИ ЛІВОРУЧ
    goal_tolerance_ = declare_parameter("goal_tolerance", 0.2);

    // ПАРАМЕТРИ КЕРУВАННЯ
    angular_speed_ = declare_parameter("angular_speed", 0.5); // РАДІАНИ ЗА СЕКУНДУ
    angle_tolerance_ = declare_parameter("angle_tolerance", 2.0);  // ГРАДУСИ
    stop_distance_ = declare_parameter("stop_distance", 0.25);     // МЕТРИ
    max_steps_ = declare_parameter("max_steps", 200);

    // ПАПКА ДЛЯ ЗАПИСУ РЕЗУЛЬТАТІВ
    const char * home = std::getenv("HOME");
    std::string default_dir = std::string(home ? home : ".") + "/ros2_ws/logs";
    log_dir_ = declare_parameter("log_dir", default_dir);
    std::filesystem::create_directories(log_dir_);
    steps_log_.open(log_dir_ + "/steps.csv");
    steps_log_ << "step,time,x,y,yaw_deg,goal_angle_deg,safe_angle_deg,obstacles\n";
    fields_log_.open(log_dir_ + "/fields.csv");
    fields_log_ << "step,theta,f_rep,f_att,f_total\n";

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&ObstacleAvoider::scanCallback, this, std::placeholders::_1));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      std::bind(&ObstacleAvoider::odomCallback, this, std::placeholders::_1));

    // НОВА ЦІЛЬ З RVIZ ЧЕРЕЗ КНОПКУ 2D GOAL POSE
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", 10,
      std::bind(&ObstacleAvoider::goalCallback, this, std::placeholders::_1));

    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);

    // ЦИКЛ КЕРУВАННЯ 10 РАЗІВ НА СЕКУНДУ
    timer_ = create_wall_timer(100ms, std::bind(&ObstacleAvoider::controlLoop, this));

    RCLCPP_INFO(
      get_logger(), "Obstacle avoider started. Goal (%.2f, %.2f) m. Logs in %s",
      goal_x_, goal_y_, log_dir_.c_str());
  }

private:
  enum class State {Compute, RotateToSafe, MoveForward, RotateToGoal, Done};

  // ЛІДАР: ЗБЕРІГАЄМО ОСТАННІЙ СКАН У ФОРМАТІ СТАТТІ
  // dist_[i] ЦЕ ВІДСТАНЬ ПІД КУТОМ (i МІНУС 179) ГРАДУСІВ
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    dist_.assign(360, msg->range_max);
    for (int i = 0; i < 360; ++i) {
      int angle = i - 179;
      int lidar_index = (angle + 360) % 360;
      double r = msg->ranges[lidar_index];
      if (std::isfinite(r)) {
        dist_[i] = r;
      }
    }
    range_max_ = msg->range_max;
    have_scan_ = true;
  }

  // ОДОМЕТРІЯ: ДЕ РОБОТ І КУДИ ВІН ДИВИТЬСЯ
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    x_ = msg->pose.pose.position.x;
    y_ = msg->pose.pose.position.y;

    // ПОВОРОТ РОБОТА З КВАТЕРНІОНА
    const auto & q = msg->pose.pose.orientation;
    double siny = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    yaw_ = radToDeg(std::atan2(siny, cosy));
    have_odom_ = true;
  }

  // ОТРИМАЛИ НОВУ ЦІЛЬ З RVIZ: ЗАПАМ'ЯТОВУЄМО І ПОЧИНАЄМО РУХ ЗАНОВО
  void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    goal_x_ = msg->pose.position.x;
    goal_y_ = msg->pose.position.y;
    goal_start_step_ = step_;
    state_ = State::Compute;
    RCLCPP_INFO(get_logger(), "New goal (%.2f, %.2f) m", goal_x_, goal_y_);
  }

  // ГОЛОВНИЙ ЦИКЛ: АЛГОРИТМ З РИС. 5 У СТАТТІ
  void controlLoop()
  {
    if (!have_scan_ || !have_odom_) {
      return;
    }
    if (state_ == State::Done) {
      publishVelocity(0.0, 0.0);
      return;
    }

    // ЧИ ДОЇХАЛИ ДО ЦІЛІ
    double dx = goal_x_ - x_;
    double dy = goal_y_ - y_;
    if (std::hypot(dx, dy) < goal_tolerance_) {
      finish("Goal reached");
      return;
    }

    // НАПРЯМОК НА ЦІЛЬ У КООРДИНАТАХ ODOM
    double goal_heading = radToDeg(std::atan2(dy, dx));

    switch (state_) {
      case State::Compute: {
          if (step_ - goal_start_step_ >= max_steps_) {
            finish("Max steps reached, possible local minimum");
            return;
          }
          ++step_;

          // КУТ НА ЦІЛЬ ВІДНОСНО РОБОТА
          double goal_rel = normalizeAngle(goal_heading - yaw_);

          std::vector<Obstacle> obstacles = findObstacles(dist_);
          FieldResult fr = computeFields(obstacles, range_max_, goal_rel);
          target_yaw_ = normalizeAngle(yaw_ + fr.safe_angle);

          writeLogs(goal_rel, fr, obstacles.size());
          RCLCPP_INFO(
            get_logger(), "Step %d: goal %.0f deg, safe %.0f deg, %zu obstacles",
            step_, goal_rel, fr.safe_angle, obstacles.size());

          state_ = State::RotateToSafe;
          break;
        }

      case State::RotateToSafe:
        if (rotateTo(target_yaw_)) {
          move_start_ = now();
          state_ = State::MoveForward;
        }
        break;

      case State::MoveForward: {
          double elapsed = (now() - move_start_).seconds();
          if (frontDistance() < stop_distance_) {
            publishVelocity(0.0, 0.0);
            RCLCPP_WARN(get_logger(), "Obstacle too close ahead, recomputing");
            state_ = State::Compute;
          } else if (elapsed >= move_time_) {
            publishVelocity(0.0, 0.0);
            state_ = State::RotateToGoal;
          } else {
            publishVelocity(linear_speed_, 0.0);
          }
          break;
        }

      case State::RotateToGoal:
        if (rotateTo(goal_heading)) {
          state_ = State::Compute;
        }
        break;

      case State::Done:
        break;
    }
  }

  // ПОВОРОТ НА МІСЦІ ДО ЗАДАНОГО КУТА, ПОВЕРТАЄ true КОЛИ ГОТОВО
  bool rotateTo(double target_deg)
  {
    double err = normalizeAngle(target_deg - yaw_);
    if (std::fabs(err) < angle_tolerance_) {
      publishVelocity(0.0, 0.0);
      return true;
    }
    // ЧИМ БЛИЖЧЕ ДО ЦІЛЬОВОГО КУТА, ТИМ ПОВІЛЬНІШЕ ПОВЕРТАЄМО
    double w = std::clamp(1.5 * degToRad(err), -angular_speed_, angular_speed_);
    if (std::fabs(w) < 0.1) {
      w = std::copysign(0.1, w);
    }
    publishVelocity(0.0, w);
    return false;
  }

  // НАЙМЕНША ВІДСТАНЬ У СЕКТОРІ 15 ГРАДУСІВ ПРАВОРУЧ І ЛІВОРУЧ ВІД НАПРЯМКУ РУХУ
  double frontDistance()
  {
    double m = range_max_;
    for (int angle = -15; angle <= 15; ++angle) {
      m = std::min(m, dist_[angle + 179]);
    }
    return m;
  }

  void publishVelocity(double v, double w)
  {
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = now();
    cmd.header.frame_id = "base_link";
    cmd.twist.linear.x = v;
    cmd.twist.angular.z = w;
    cmd_pub_->publish(cmd);
  }

  void finish(const std::string & reason)
  {
    state_ = State::Done;
    publishVelocity(0.0, 0.0);
    steps_log_.flush();
    fields_log_.flush();
    RCLCPP_INFO(
      get_logger(), "%s after %d steps", reason.c_str(), step_ - goal_start_step_);
  }

  // ЗАПИС РЕЗУЛЬТАТІВ КРОКУ У ФАЙЛИ ДЛЯ ГРАФІКІВ
  void writeLogs(double goal_rel, const FieldResult & fr, size_t n_obstacles)
  {
    steps_log_ << step_ << "," << now().seconds() << "," << x_ << "," << y_ << ","
               << yaw_ << "," << goal_rel << "," << fr.safe_angle << ","
               << n_obstacles << "\n";
    for (int i = 0; i < 360; ++i) {
      fields_log_ << step_ << "," << (i - 179) << "," << fr.f_rep[i] << ","
                  << fr.f_att[i] << "," << fr.f_total[i] << "\n";
    }
    steps_log_.flush();
    fields_log_.flush();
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

    // ЗКЛЕЮЄМО ПЕРЕШКОДУ, ЯКА ПЕРЕТИНАЄ МЕЖУ 180 І МІНУС 179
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
  FieldResult computeFields(
    const std::vector<Obstacle> & obstacles, double d_max, double goal_angle)
  {
    // КРОК 3: ЦЕНТР, ПІВШИРИНА І АМПЛІТУДА КОЖНОЇ ПЕРЕШКОДИ
    std::vector<double> centers;
    std::vector<double> sigmas;
    std::vector<double> amplitudes;

    for (const auto & o : obstacles) {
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

    // КРОКИ 4 І 5: ПОЛЯ ДЛЯ ВСІХ КУТІВ І ЇХ МІНІМУМ
    FieldResult r;
    r.f_rep.resize(360);
    r.f_att.resize(360);
    r.f_total.resize(360);
    r.safe_angle = goal_angle;
    double best = std::numeric_limits<double>::max();

    for (int i = 0; i < 360; ++i) {
      int theta = i - 179;

      // ФОРМУЛИ 4 І 6: ВІДШТОВХУВАЛЬНЕ ПОЛЕ
      double rep = 0.0;
      for (size_t k = 0; k < centers.size(); ++k) {
        rep += amplitudes[k] *
          std::exp(-std::sqrt(2.0) * angleDiff(centers[k], theta) / sigmas[k]);
      }

      // ФОРМУЛА 7: ПРИТЯГУВАЛЬНЕ ПОЛЕ, РІЗНИЦЯ КУТІВ У РАДІАНАХ
      double att = gamma_ * degToRad(angleDiff(goal_angle, theta));

      // ФОРМУЛА 8
      double total = rep + att;

      r.f_rep[i] = rep;
      r.f_att[i] = att;
      r.f_total[i] = total;

      // ФОРМУЛА 9
      if (total < best) {
        best = total;
        r.safe_angle = theta;
      }
    }

    return r;
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // ПАРАМЕТРИ
  double threshold_;
  double gamma_;
  double robot_radius_;
  double linear_speed_;
  double move_time_;
  double goal_x_;
  double goal_y_;
  double goal_tolerance_;
  double angular_speed_;
  double angle_tolerance_;
  double stop_distance_;
  int max_steps_;
  std::string log_dir_;

  // ОСТАННІ ДАНІ ДАТЧИКІВ
  std::vector<double> dist_;
  double range_max_ {3.5};
  bool have_scan_ {false};
  double x_ {0.0};
  double y_ {0.0};
  double yaw_ {0.0};
  bool have_odom_ {false};

  // СТАН АЛГОРИТМУ
  State state_ {State::Compute};
  int step_ {0};
  int goal_start_step_ {0};
  double target_yaw_ {0.0};
  rclcpp::Time move_start_;

  std::ofstream steps_log_;
  std::ofstream fields_log_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleAvoider>());
  rclcpp::shutdown();
  return 0;
}