import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # ГОТОВИЙ ЗАПУСК СВІТУ TURTLEBOT3 У GAZEBO
    tb3_launch = os.path.join(
        get_package_share_directory("turtlebot3_gazebo"),
        "launch", "turtlebot3_world.launch.py")
    gazebo = IncludeLaunchDescription(PythonLaunchDescriptionSource(tb3_launch))

    # МАЛЮВАННЯ ШЛЯХУ
    path_drawer = Node(
        package="robot_path", executable="path_drawer",
        parameters=[{"use_sim_time": True}], output="screen")

    # RVIZ З ТВОЇМИ НАЛАШТУВАННЯМИ
    rviz = Node(
        package="rviz2", executable="rviz2",
        arguments=["-d", os.path.expanduser("~/ros2_ws/robot_path.rviz")],
        parameters=[{"use_sim_time": True}])

    # АЛГОРИТМ ОБ'ЇЗДУ ПЕРЕШКОД
    avoider = Node(
        package="robot_path", executable="obstacle_avoider",
        parameters=[{"use_sim_time": True}], output="screen")

    # АЛГОРИТМ СТАРТУЄ ЧЕРЕЗ 10 СЕКУНД, КОЛИ GAZEBO ВЖЕ ГОТОВИЙ
    return LaunchDescription([
        gazebo,
        path_drawer,
        rviz,
        TimerAction(period=10.0, actions=[avoider]),
    ])