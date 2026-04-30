import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    world_file = os.path.join(
        get_package_share_directory('smoke_slam_sim'),
        'worlds', 'smoke_room.sdf'
    )

    # Start Gazebo
    gazebo = ExecuteProcess(
        cmd=['ign', 'gazebo', world_file, '-r'],
        output='screen'
    )

    # ROS2 <-> Gazebo bridge for all sensors
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            # LiDAR
            '/world/smoke_room/model/slam_robot/link/lidar_link/sensor/gpu_lidar/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/world/smoke_room/model/slam_robot/link/lidar_link/sensor/gpu_lidar/scan/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
            # Camera
            '/world/smoke_room/model/slam_robot/link/camera_link/sensor/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/world/smoke_room/model/slam_robot/link/camera_link/sensor/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            # IMU
            '/world/smoke_room/model/slam_robot/link/imu_link/sensor/imu_sensor/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            # Odometry (ground truth for evaluation)
            '/model/slam_robot/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            # Cmd vel (to drive the robot)
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
        ],
        remappings=[
            ('/world/smoke_room/model/slam_robot/link/lidar_link/sensor/gpu_lidar/scan/points', '/velodyne_points'),
            ('/world/smoke_room/model/slam_robot/link/camera_link/sensor/camera/image',         '/camera/image_raw'),
            ('/world/smoke_room/model/slam_robot/link/camera_link/sensor/camera/camera_info',   '/camera/camera_info'),
            ('/world/smoke_room/model/slam_robot/link/imu_link/sensor/imu_sensor/imu',          '/imu/data'),
            ('/model/slam_robot/odometry',                                                       '/ground_truth/odometry'),
        ],
        output='screen'
    )

    # Toggle smoke on/off every 10 seconds via ign topic CLI
    smoke_toggle = Node(
        package='smoke_slam_sim',
        executable='smoke_toggle',
        parameters=[{'on_secs': 10.0, 'off_secs': 10.0}],
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        TimerAction(period=3.0, actions=[bridge]),
        TimerAction(period=5.0, actions=[smoke_toggle]),
    ])
