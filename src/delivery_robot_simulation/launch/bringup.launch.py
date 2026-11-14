import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = "delivery_robot_simulation"


def pick(share, rel):
    """설치된 경로에 있으면 그걸 쓰고, 없으면 src 폴더의 원본을 쓴다."""
    installed = os.path.join(share, rel)
    if os.path.exists(installed):
        return installed
    return os.path.expanduser(os.path.join("~/ros2_ws/src", PKG, rel))


def generate_launch_description():
    share = get_package_share_directory(PKG)
    nav2_share = get_package_share_directory("nav2_bringup")

    map_file = LaunchConfiguration("map")
    amcl_params = LaunchConfiguration("amcl_params")
    nav2_params = LaunchConfiguration("nav2_params")
    use_rviz = LaunchConfiguration("rviz")

    common = {
        "use_sim_time": "True",
        "autostart": "True",
        "use_composition": "False",
    }

    # 1) Gazebo + 로봇 + 브리지 (기존 launch 그대로 사용)
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(pick(share, "launch/simulation.launch.py"))
    )

    # 2) 지도 서버 + AMCL 위치 추정
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "localization_launch.py")
        ),
        launch_arguments={
            **common,
            "map": map_file,
            "params_file": amcl_params,
        }.items(),
    )

    # 3) Nav2 경로 계획 + 주행
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            **common,
            "params_file": nav2_params,
        }.items(),
    )

    # 4) Nav2용 RViz (rviz:=true 일 때만)
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_nav",
        arguments=[
            "-d",
            os.path.join(nav2_share, "rviz", "nav2_default_view.rviz"),
        ],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(use_rviz),
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "map", default_value=pick(share, "maps/delivery_room.yaml")),
        DeclareLaunchArgument(
            "amcl_params", default_value=pick(share, "config/amcl.yaml")),
        DeclareLaunchArgument(
            "nav2_params", default_value=pick(share, "config/nav2_params.yaml")),
        DeclareLaunchArgument("rviz", default_value="false"),

        simulation,
        # Gazebo와 /clock이 먼저 떠야 해서 조금 늦게 시작한다.
        TimerAction(period=8.0, actions=[localization]),
        TimerAction(period=14.0, actions=[navigation]),
        TimerAction(period=14.0, actions=[rviz]),
    ])
