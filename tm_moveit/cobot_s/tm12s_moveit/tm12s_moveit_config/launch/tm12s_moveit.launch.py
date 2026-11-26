############################################################################################### 
#  tm12s_moveit.launch.py
#
#  Various portions of the code are based on original source from 
#  The reference: "https://github.com/moveit/moveit2/tree/main/moveit_ros/moveit_servo/launch"
#  and are used in accordance with the following license.
#  "https://github.com/moveit/moveit2/blob/main/LICENSE.txt"
############################################################################################### 

import os
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # Declare arguments captured from command line
    driver_args = []
    if len(sys.argv) >= 5:
        for i in range(4, len(sys.argv)):
            driver_args.append(sys.argv[i])

    # Configure specific arguments
    # db_arg = DeclareLaunchArgument(
    #     "db", default_value="False", description="Database flag"
    # )

    robot_ip_arg = DeclareLaunchArgument(
        'robot_ip',
        default_value='192.168.10.2',
        description="The real Techman Cobot's IP address"
    )
    robot_ip = LaunchConfiguration('robot_ip')

    use_sim_only_arg = DeclareLaunchArgument(
        'use_sim_only',
        default_value='false',
        description='If false, connect to the real robot.'
    )
    use_sim_only = LaunchConfiguration('use_sim_only')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Using or not time from simulation'
    )
    use_sim_time = LaunchConfiguration('use_sim_time')

    # Configure robot_description
    tm_robot_type = 'tm12s'
    description_package = 'tm12s_description'
    moveit_config_package = 'tm12s_moveit_config'
    
    # Configure path references (Relative path specific to MoveItConfigsBuilder)
    xacro_relative_path = 'config/tm12s.urdf.xacro'
    srdf_relative_path = 'config/tm12s.srdf'
    controller_relative_path = 'config/moveit_controllers.yaml'
    joint_limits_relative_path = 'config/joint_limits.yaml'
    sensors_3d_relative_path = 'config/sensors_3d.yaml'
    rviz_relative_path = 'rviz/moveit.rviz'

    # Get the absolute paths
    moveit_config_share = get_package_share_directory(moveit_config_package)

    # MoveIt Configuration
    moveit_config = (
        MoveItConfigsBuilder(tm_robot_type, package_name=moveit_config_package)
        .robot_description(file_path=xacro_relative_path)
        .robot_description_semantic(file_path=srdf_relative_path)
        .trajectory_execution(file_path=controller_relative_path)
        .joint_limits(file_path=joint_limits_relative_path)
        .sensors_3d(file_path=sensors_3d_relative_path)
        .to_moveit_configs()
    )

    # Update Trajectory Execution parameters
    moveit_config.trajectory_execution.update({
        'trajectory_execution.action_monitor_rate': 20.0,
        'trajectory_execution.allowed_start_tolerance': 0.05,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
    })

    # Move Group Node: Start the actual move_group node/action server
    run_move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            moveit_config.to_dict(),
            {'use_sim_time': use_sim_time},
        ],
        arguments=['--ros-args', '--log-level', 'info'],
    )

    # RViz2 Node:
    rviz_config_file = os.path.join(moveit_config_share, rviz_relative_path)

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        # name='rviz2_moveit',
        output='log',
        arguments=['-d', rviz_config_file],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            {'use_sim_time': use_sim_time},
        ],
    )

    # Static TF Node:
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_transform_publisher',
        output='log',
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', '0.0',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', 'world', '--child-frame-id', 'base_link'
        ]
    )

    # Robot State Publisher Node: Publishes tf's for the robot
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[
            moveit_config.robot_description,
        ],
    )

    # ros2_control Node: Active ONLY during simulation mode
    ros2_controllers_path = os.path.join(moveit_config_share, 'config', 'ros2_controllers.yaml')
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        condition=IfCondition(use_sim_only),
        parameters=[
            ros2_controllers_path,
        ],
        remappings=[
            ('/controller_manager/robot_description', '/robot_description'),
        ],
        output='both',
    )

    # Spawner for controllers: Active ONLY during simulation mode
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        condition=IfCondition(use_sim_only),
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager',
        ],
    )

    tm_arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        condition=IfCondition(use_sim_only),
        arguments=[
            'tmr_arm_controller',
            '--controller-manager',
            '/controller_manager',
        ],
    )

    # Techman Robot Joint Driver Node:
    tm_driver_node = Node(
        package='tm_driver',
        executable='tm_driver',
        output='screen',
        arguments=driver_args if driver_args else [],
        condition=UnlessCondition(use_sim_only),
        parameters=[
            {
                'robot_ip': robot_ip,
            }
        ]
    )

    # Warehouse mongodb server
    # db_config = LaunchConfiguration("db")
    # mongodb_server_node = Node(
    #     package="warehouse_ros_mongo",
    #     executable="mongo_wrapper_ros.py",
    #     parameters=[
    #         {"warehouse_port": 33829},
    #         {"warehouse_host": "localhost"},
    #         {"warehouse_plugin": "warehouse_ros_mongo::MongoDatabaseConnection"},
    #     ],
    #     output="screen",
    #     condition=IfCondition(db_config),
    # )

    # List of nodes to be launched
    return LaunchDescription(
        [
            # db_arg,
            robot_ip_arg,
            use_sim_only_arg,
            use_sim_time_arg,
            tm_driver_node,
            rviz_node,
            static_tf,
            robot_state_publisher,
            run_move_group_node,
            ros2_control_node,
            # mongodb_server_node,
            joint_state_broadcaster_spawner,
            tm_arm_controller_spawner,
        ]
    )
