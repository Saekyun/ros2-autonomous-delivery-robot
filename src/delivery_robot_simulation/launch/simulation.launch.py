from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 로봇 모델 파일 경로
    xacro_file = PathJoinSubstitution([
        FindPackageShare("delivery_robot_description"),
        "urdf",
        "delivery_robot.urdf.xacro",
    ])

    # Xacro를 URDF 문자열로 변환
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file]),
        value_type=str,
    )

    # 벽과 장애물이 있는 월드 파일 경로
    world_file = PathJoinSubstitution([
        FindPackageShare("delivery_robot_simulation"),
        "worlds",
        "delivery_world.sdf",
    ])

    # Gazebo 실행: -r은 시뮬레이션을 바로 시작
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("ros_gz_sim"),
                "launch",
                "gz_sim.launch.py",
            ])
        ),
        launch_arguments={
            "gz_args": ["-r -s ", world_file],
        }.items(),
    )

    # URDF와 관절 상태를 이용해 로봇 각 부품의 TF를 발행
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True,
        }],
        output="screen",
    )

    # Gazebo 월드에 로봇 생성
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "robot_description",
            "-name", "delivery_robot",
            "-x", "0.0",
            "-y", "0.0",
            "-z", "0.05",
        ],
        output="screen",
    )

    # ROS와 Gazebo 사이에 메시지를 전달
    # [ 기호는 Gazebo -> ROS 단방향 전달을 의미
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            # ROS -> Gazebo: 이동 명령
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",

            # Gazebo -> ROS: 위치·속도 정보
            "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",

            # Gazebo -> ROS: odom과 base_footprint의 관계
            "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",

            # Gazebo -> ROS: LiDAR 측정
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",

            # Gazebo -> ROS: 실제 좌우 바퀴 각도
            "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",

            # Gazebo -> ROS: 시뮬레이션 시간
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        ],
        output="screen",
    )

    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        spawn_robot,
        bridge,
    ])