# Obstacle avoider: Laplace APFM для TurtleBot3

Реалізація модифікованого методу штучних потенціальних полів з функціями Лапласа
(Laplace Artificial Potential Field Method) для уникнення перешкод мобільним роботом
у реальному часі.

## Технології

- Ubuntu 24.04, ROS 2 Jazzy
- Gazebo Harmonic, TurtleBot3 Burger
- C++ (rclcpp), RViz2
- Python (matplotlib) для графіків

## Структура

```
src/robot_path/
├── src/
│   ├── obstacle_avoider.cpp   алгоритм Laplace APFM і керування роботом
│   └── path_drawer.cpp        публікує пройдений шлях у /robot_path для RViz
├── launch/
│   └── navigation.launch.py   запуск усього проєкту однією командою
├── CMakeLists.txt
└── package.xml
robot_path.rviz                налаштування RViz
plot_results.py                графіки траєкторії і полів
```

## Як працює алгоритм

1. Лідар дає 360 відстаней з кроком 1°. Кути переводяться в діапазон від −179° до 180°.
2. Перешкоди: неперервні ділянки, де відстань менша за поріг (1 м).
3. Для кожної перешкоди: центр θk, півширина σk (з розширенням на радіус робота), відстань dk.
4. Відштовхувальне поле: сума функцій Лапласа (формули 4–6).
5. Притягувальне поле до цілі (формула 7).
6. Безпечний напрямок: мінімум повного поля (формули 8–9).
7. Робот повертається на безпечний кут, їде 1 с, повертається до цілі й повторює (рис. 5 у статті).

## Встановлення

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-turtlebot3 \
  ros-jazzy-turtlebot3-simulations ros-jazzy-turtlebot3-teleop python3-matplotlib
echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc

mkdir -p ~/ros2_ws && cd ~/ros2_ws
git clone https://github.com/DiBulhakova/Obstacle-avoider.git .
colcon build --packages-select robot_path
source install/setup.bash
```

## Запуск

Усе разом:

```bash
ros2 launch robot_path navigation.launch.py
```

Або окремо, кожна команда в своєму терміналі:

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
ros2 run robot_path path_drawer --ros-args -p use_sim_time:=true
rviz2 -d ~/ros2_ws/robot_path.rviz --ros-args -p use_sim_time:=true
ros2 run robot_path obstacle_avoider --ros-args -p use_sim_time:=true
```

Нову ціль можна задати кнопкою **2D Goal Pose** у RViz.

## Параметри obstacle_avoider

| Параметр | За замовчуванням | Опис |
|---|---|---|
| `threshold` | 1.0 м | поріг виявлення перешкод |
| `gamma` | 6.36 | коефіцієнт притягувального поля |
| `robot_radius` | 0.1 м | радіус робота для розширення перешкод |
| `linear_speed` | 0.1 м/с | швидкість руху вперед |
| `move_time` | 1.0 с | тривалість руху на одному кроці |
| `goal_x`, `goal_y` | 3.5, 1.0 м | ціль відносно точки старту (кадр odom) |
| `goal_tolerance` | 0.2 м | наскільки близько до цілі вважається «доїхав» |
| `stop_distance` | 0.25 м | аварійна зупинка, якщо перешкода прямо попереду |
| `max_steps` | 200 | ліміт кроків, захист від локального мінімуму |

Приклад:

```bash
ros2 run robot_path obstacle_avoider --ros-args -p use_sim_time:=true -p goal_x:=3.0 -p goal_y:=-0.5
```

## Результати

Кожен запуск записує в `~/ros2_ws/logs/`:
- `steps.csv`: координати робота, кут на ціль і безпечний кут на кожному кроці;
- `fields.csv`: відштовхувальне, притягувальне і повне поле для всіх 360 кутів на кожному
