"""Launch MoveIt 2 and the MyCobot 280 TCP hardware bridge."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    host = LaunchConfiguration('server_host')
    port = LaunchConfiguration('server_port')
    use_rviz = LaunchConfiguration('use_rviz')

    description_share = FindPackageShare('mycobot_description')
    bridge_share = FindPackageShare('mycobot_hardware_bridge')
    moveit_share = FindPackageShare('mycobot_moveit_config')
    xacro_file = PathJoinSubstitution([
        description_share, 'urdf', 'robots', 'mycobot_280.urdf.xacro'])
    robot_description = ParameterValue(Command([
        'xacro ', xacro_file,
        ' robot_variant:=jetson_nano',
        ' use_gazebo:=false use_gripper:=false add_world:=true',
    ]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            'server_host', default_value='192.168.10.10',
            description='IP address or hostname of the running pymycobot server'),
        DeclareLaunchArgument(
            'server_port', default_value='9000',
            description='TCP port of the running pymycobot server'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Start the MoveIt RViz configuration'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': False,
            }],
        ),
        Node(
            package='mycobot_hardware_bridge',
            executable='trajectory_bridge',
            name='mycobot_trajectory_bridge',
            output='screen',
            parameters=[
                PathJoinSubstitution([
                    bridge_share, 'config', 'mycobot_280_socket.yaml']),
                {'server_host': host, 'server_port': port},
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                moveit_share, 'launch', 'move_group.launch.py'])),
            launch_arguments={
                'robot_name': 'mycobot_280',
                'robot_variant': 'jetson_nano',
                'use_gripper': 'false',
                'srdf_file': 'mycobot_280_arm_only.srdf',
                'use_sim_time': 'false',
                'use_rviz': use_rviz,
                'moveit_controllers_file': 'moveit_controllers_hardware.yaml',
            }.items(),
        ),
    ])
