"""Launch only MoveIt RViz on a workstation connected to the robot's ROS domain."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    def configure_rviz(context):
        moveit_package = 'mycobot_moveit_config'
        package_share = FindPackageShare(moveit_package).find(moveit_package)
        config_path = os.path.join(package_share, 'config', 'mycobot_280')

        moveit_config = (
            MoveItConfigsBuilder('mycobot_280', package_name=moveit_package)
            .robot_description(mappings={
                'robot_variant': 'jetson_nano',
                'use_gripper': 'false',
            })
            .robot_description_semantic(file_path=os.path.join(
                config_path, 'mycobot_280_arm_only.srdf'))
            .robot_description_kinematics(file_path=os.path.join(
                config_path, 'kinematics.yaml'))
            .joint_limits(file_path=os.path.join(
                config_path, 'joint_limits.yaml'))
            .trajectory_execution(file_path=os.path.join(
                config_path, 'moveit_controllers_hardware.yaml'))
            .planning_pipelines(
                # Planning is performed by the remote move_group. RViz only needs
                # the default pipeline metadata for its MotionPlanning panel.
                pipelines=['ompl'],
                default_planning_pipeline='ompl')
            .to_moveit_configs()
        )

        return [Node(
            package='rviz2',
            executable='rviz2',
            name='mycobot_remote_rviz',
            output='screen',
            arguments=[
                '-d', os.path.join(package_share, 'rviz', 'move_group.rviz'),
            ],
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                moveit_config.joint_limits,
                moveit_config.planning_pipelines,
                {'use_sim_time': use_sim_time},
            ],
        )]

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            choices=['true', 'false'],
            description='Use a remote simulation clock instead of wall time'),
        OpaqueFunction(function=configure_rviz),
    ])
