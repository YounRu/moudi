# spawn_robot.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    # 1. 指定文件路径
    xacro_file = os.path.join(get_package_share_directory('myloader_description_pkg'), 'urdf', 'myloader.urdf.xacro')
    world_file = os.path.join(get_package_share_directory('myloader_description_pkg'), 'worlds', 'test.sdf')

    # 2. 解析 Xacro 得到 XML 字符串
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    # 3. 启动 Gazebo 仿真环境 (包含你的 world)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')]),
        launch_arguments={'gz_args': world_file}.items()
    )

    # 4. 运行 robot_state_publisher (将机器人模型发布到 /robot_description 话题)
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_raw, 'use_sim_time': True}]
    )

    # 5. 使用 'create' 节点将话题中的机器人“生成”到 Gazebo 世界中
    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-string', robot_description_raw,
               '-name', 'vehicle_blue',
               '-x', '0', '-y', '0', '-z', '1.675',
               '--allow-renaming', 'false'],
        output='screen'
    )

    arm_one_two_bridge_joint = Node(
        package='myloader_description_pkg',
        executable='arm_one_two_bridge'
    )

    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge_1',
        arguments=[
            '/left_front_wheel_vel@std_msgs/msg/Float64@gz.msgs.Double',
            '/right_front_wheel_vel@std_msgs/msg/Float64@gz.msgs.Double',
            '/left_rear_wheel_vel@std_msgs/msg/Float64@gz.msgs.Double',
            '/right_rear_wheel_vel@std_msgs/msg/Float64@gz.msgs.Double',
            '/left_steer_angle_pos@std_msgs/msg/Float64@gz.msgs.Double',
            '/right_steer_angle_pos@std_msgs/msg/Float64@gz.msgs.Double',

            '/arm_one_joint@std_msgs/msg/Float64@gz.msgs.Double',
            '/arm_one_two_bridge_joint@std_msgs/msg/Float64@gz.msgs.Double',
            '/arm_two_joint@std_msgs/msg/Float64@gz.msgs.Double',
            
            '/model/vehicle_blue/pose@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V',
            '/model/vehicle_blue/odometry@nav_msgs/msg/Odometry@ignition.msgs.Odometry',
            '/joint_states@sensor_msgs/msg/JointState@gz.msgs.Model',

            '/imu@sensor_msgs/msg/Imu@gz.msgs.IMU', 

            '/lidar_helios_cloud/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked', 
            '/lidar_airy_cloud/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked', 
            
            '/navsat/fix@sensor_msgs/msg/NavSatFix@gz.msgs.NavSat',

            '/millimeter_lidar_cloud/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked', 

            '/ultrasonic_40_lidar_cloud/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked', 
            '/ultrasonic_41_lidar_cloud/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked', 
            '/ultrasonic_42_lidar_cloud/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked', 
            '/ultrasonic_43_lidar_cloud/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked', 
        ],
        remappings=[('/model/vehicle_blue/pose', '/tf')],
        output='screen',
    )


    return LaunchDescription([
        gazebo,
        node_robot_state_publisher,
        gz_spawn_entity,
        arm_one_two_bridge_joint,
        ros_gz_bridge,
    ])