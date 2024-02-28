#!/usr/bin/env python

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import LaunchConfigurationNotEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, SetParameter


def generate_launch_description():

    params_arg = DeclareLaunchArgument('params', default_value='params.yml')
    config = PathJoinSubstitution([
        get_package_share_directory("sample_package_cpp"), "config",
        LaunchConfiguration('params')
    ])

    node_name_default = 'sample_package_cpp_node'
    node_name_arg = DeclareLaunchArgument('node_name',
                                          default_value=node_name_default)

    input_topic_arg = DeclareLaunchArgument('input_topic',
                                            default_value='~/topic')
    output_topic_arg = DeclareLaunchArgument('output_topic',
                                             default_value='~/topic')

    startup_state_arg = DeclareLaunchArgument('startup_state',
                                              default_value='None')

    node = LifecycleNode(
        package="sample_package_cpp",
        executable="sample_package_cpp_node",
        name=LaunchConfiguration('node_name'),
        namespace="",
        output="screen",
        emulate_tty=True,
        parameters=[config],
        remappings=[('~/input_topic', LaunchConfiguration('input_topic')),
                    ('~/output_topic', LaunchConfiguration('output_topic'))],
    )

    node_group = GroupAction(actions=[
        SetParameter(name='startup_state',
                     value=LaunchConfiguration('startup_state'),
                     condition=LaunchConfigurationNotEquals(
                         'startup_state', "None")), node
    ])

    return LaunchDescription([
        params_arg,
        node_name_arg,
        input_topic_arg,
        output_topic_arg,
        startup_state_arg,
        node_group,
    ])
