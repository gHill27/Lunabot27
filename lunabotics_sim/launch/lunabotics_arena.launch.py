import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription, TimerAction, DeclareLaunchArgument,
    SetEnvironmentVariable, ExecuteProcess
    )
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


WORLD_NAME = 'lunabotics_artemis_arena'
WORLD_STEP = '0.01'

def generate_launch_description():
    pkg_path = get_package_share_directory('lunabotics_sim')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    #--------------- Launch Configurations ------------
    use_sim = LaunchConfiguration('use_sim')
    use_sim_time = LaunchConfiguration('use_sim_time')
    headless = LaunchConfiguration('headless')
    use_realsense = LaunchConfiguration('use_realsense')
    use_astra = LaunchConfiguration('use_astra')

    # ---------------- Launch arguments ----------------
    args = [
        DeclareLaunchArgument('use_sim', default_value='true',
                              description='Launch Gazebo (true) or real hardware (false)'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use /clock instead of wall time'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Gazebo server only, no GUI'),
        DeclareLaunchArgument('use_realsense', default_value='false',
                              description='Launch RealSense hardware nodes (sim off only)'),
        DeclareLaunchArgument('use_astra', default_value='false',
                              description='Launch Astra hardware nodes (sim off only)'),
    ]
    set_sim_time = SetParameter(
        name='use_sim_time',
        value=ParameterValue(use_sim_time, value_type=bool))
    

    # ---------------- Gazebo resource path ----------------
    # One SetEnvironmentVariable that keeps whatever is already set, and adds
    # the arena models plus the install "share" folder (parent of lunabotics_sim).
    world_path = os.path.join(pkg_path, 'worlds', 'artemis_arena.sdf')
    models_dir = os.path.join(pkg_path, 'models')
    share_parent = os.path.dirname(pkg_path)

    paths = [models_dir, share_parent]
    for var in ('GZ_SIM_RESOURCE_PATH', 'IGN_GAZEBO_RESOURCE_PATH'):
        existing = os.environ.get(var, '')
        if existing:
            paths.append(existing)
    resource_path = os.pathsep.join(paths)

    set_gz_path = SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path)
    set_ign_path = SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resource_path)

    # ---------------- Gazebo + arena ----------------
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': [
                PythonExpression([
                    "'-r -s ' if '", headless,
                    "'.strip().lower() in ('true', '1', 'yes') else '-r '"]),
                world_path,
            ],
        }.items(),
        condition=IfCondition(use_sim),
    )

    # ---------------- Robot description ----------------
    xacro_file = os.path.join(pkg_path, 'urdf', 'lunabot.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()
    robot_description = robot_description.replace(
        'package://lunabotics_sim/', 'file://' + pkg_path + '/')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
            'publish_frequency': 50.0,
        }],
        condition=IfCondition(use_sim),
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', '/robot_description',
            '-name', 'lunabot',
            '-x', '1.6', '-y', '-1.4', '-z', '0.15',
        ],
        output='screen',
        condition=IfCondition(use_sim),
    )
    motor_cmd_node = Node(
        package='lunabotics_sim',
        executable='motor_interface.py',
        output='screen',
        parameters= [{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_sim),
    )

    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/realsense_depth_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/realsense_depth_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/realsense_depth_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/orbbec_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/orbbec_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/orbbec_camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/orbbec_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            # Joint states (Gazebo -> ROS)
            '/lunabot/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            # Joint commands (ROS -> Gazebo)
            '/lunabot/steer_front_left/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
            '/lunabot/steer_front_right/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
            '/lunabot/bucket/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
            '/lunabot/wheel_front_left/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double',
            '/lunabot/wheel_front_right/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double',
            '/lunabot/wheel_rear_left/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double',
            '/lunabot/wheel_rear_right/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double',
        ],
        remappings=[
            ('/lunabot/joint_states', '/joint_states'),
            ('/realsense_depth_camera/image', '/camera/camera/color/image_raw'),
            ('/realsense_depth_camera/camera_info', '/camera/camera/color/camera_info'),
            ('/realsense_depth_camera/depth_image', '/camera/camera/depth/image_raw'),
        ],
        output='screen',
        condition=IfCondition(use_sim),
    )

    # ---------------- Real hardware cameras (sim off only) ----------------
    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'
            ])
        ),
        launch_arguments={
            'enable_color': 'true',
            'enable_depth': 'true',
            'rgb_camera.color_profile': '640x480x30',
            'depth_module.depth_profile': '640x480x30',
        }.items(),
        condition=IfCondition(PythonExpression([
            "'", use_sim, "'.lower() == 'false' and '", use_realsense, "'.lower() == 'true'"
        ])),
    )
    astra_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('astra_camera'), 'launch', 'astra.launch.xml'
            ])
        ),
        condition=IfCondition(PythonExpression([
            "'", use_sim, "'.lower() == 'false' and '", use_astra, "'.lower() == 'true'"
        ])),
    )

    # Optional nodes, add to the LaunchDescription below when needed.
    fiducial_node = Node(package='lunabotics_sim', executable='fiducial.py',
                         name='fiducial_node', output='screen')
    canny_node = Node(package='lunabotics_sim', executable='CannyEdgeDetector.py',
                      name='canny_node', output='screen')
    orb_node = Node(package='lunabotics_sim', executable='OrbDetector.py',
                    name='orb_node', output='screen')
    depth_node = Node(package='lunabotics_sim', executable='Depth.py',
                      name='depth_node', output='screen')

    # Give Gazebo a few seconds to load the world before spawning the robot.
    delayed_spawn = TimerAction(period=4.0, actions=[spawn_entity])
    delayed_bridge = TimerAction(period=5.0, actions=[ros_gz_bridge])

    return LaunchDescription([
        *args,
        set_sim_time,
        set_gz_path,
        set_ign_path,
        gz_sim,
        realsense_launch,
        astra_launch,
        robot_state_publisher,
        motor_cmd_node,
        delayed_spawn,
        delayed_bridge,
    ])