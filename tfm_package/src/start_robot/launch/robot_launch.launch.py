import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():


    # The following node is to be first executed manually to command the twist values to the robot. It is commented out here to avoid automatic execution.
    # read_position_node = Node(
    #     package='motor_interface',
    #     executable='read_position',   
    #     name='controller_input',
    #     output='screen'
    # )

    # Converts to right_wheel velocity and left_wheel velocity and publishes to /wheel_speed_topic
    kinematics_node = Node(
        package='motor_interface',
        executable='robot_kinematics',  
        name='differential_kinematics'
        #, output='screen'
    )
    #Publishes wheel values from encoder (every second) and writes to motors 
    motor_node = Node(
        package='motor_interface',
        executable='motor_driver_vel',   
        name='dynamixel_velocity_driver'
        #, output='screen'
    )


    # ======================== ROBOT DESCRIPTION SETUP ========================
    # 1. Find the path to the start_robot share directory
    start_robot_share_dir = get_package_share_directory('start_robot')
    
    # 2. Set the file name. 
    # Change 'robot.urdf' below to match your actual file name (e.g., 'robot.urdf.xacro' or 'my_robot.urdf')
    urdf_file_name = 'my_trtbot.urdf' 
    urdf_path = os.path.join(start_robot_share_dir, 'urdf', urdf_file_name)
    
    # 3. Create the Robot State Publisher node
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(
                Command(['xacro ', urdf_path]),
                value_type=str
            )
        }]
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen'
    )


    # 5. Create the RViz2 node
    # Optional: If you save your RViz layout, you can uncomment the config path to load it automatically.
    rviz_config_file = os.path.join(start_robot_share_dir, 'config', 'rviz_config.rviz')
    
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file]  # Uncomment if using saved configuration
    )

    # 7. GAZEBO SIMULATION SETUP
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    # 5. Gazebo Simulator Launch (corresponds to: ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="empty.sdf -r")
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': 'empty.sdf -r'}.items()
    )

    # 6. Spawn Node (corresponds to: ros2 run ros_gz_sim create -topic robot_description)
    spawn_robot_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'my_trtbot',
            '-z', '0.1'  # Spawns 10 cm in the air so it doesn't clip through the ground grid
        ],
        output='screen'
    )

    # 7. Include the launch file from rplidar_ros
    rplidar_share_dir = get_package_share_directory('rplidar_ros')
    # Locate the launch file (change rplidar_a1_launch.py to match your LIDAR model if necessary)
    rplidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rplidar_share_dir, 'launch', 'rplidar_a1_launch.py')
        )
    )


    # ======================== GAZEBO BRIDGE SETUP ========================
    # 8. Path to the gazebo_bridge.yaml file
    bridge_config_file = os.path.join(
        start_robot_share_dir,
        'config',
        'gazebo_bridge.yaml'
    )

    # 9. ROS 2 Gazebo Bridge Node
    gazebo_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': bridge_config_file
        }],
        output='screen'
    )


    return LaunchDescription([        
        kinematics_node,
        motor_node,
        robot_state_publisher_node,
        #joint_state_publisher_gui_node,
        rviz_node,
        gazebo_launch,
        spawn_robot_node,
        gazebo_bridge_node,
        #rplidar_launch
    ])