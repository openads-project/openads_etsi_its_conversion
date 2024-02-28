#!/usr/bin/env python

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import LaunchConfigurationEquals, LaunchConfigurationNotEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, SetParameter
from launch_ros.descriptions import ComposableNode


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
    composable_node_container_arg = DeclareLaunchArgument(
        'composable_node_container', default_value='own')
    composable_node = ComposableNode(
        package='sample_package_cpp',
        plugin='sample_package_cpp::'
        'SampleNode',
        name=LaunchConfiguration('node_name'),
        parameters=[config],
        remappings=[('~/input_topic', LaunchConfiguration('input_topic')),
                    ('~/output_topic', LaunchConfiguration('output_topic'))],
        extra_arguments=[{
            'use_intra_process_comms': True
        }])

    own_container = ComposableNodeContainer(
        name='sample_package_cpp_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[composable_node],
        output='screen',
        emulate_tty=True,
        condition=LaunchConfigurationEquals('composable_node_container',
                                            'own'))
    ext_container = LoadComposableNodes(
        target_container=LaunchConfiguration('composable_node_container'),
        composable_node_descriptions=[composable_node],
        condition=LaunchConfigurationNotEquals('composable_node_container',
                                               'own'))

    container_group = GroupAction(actions=[
        SetParameter(name='startup_state',
                     value=LaunchConfiguration('startup_state'),
                     condition=LaunchConfigurationNotEquals(
                         'startup_state', "None")), own_container,
        ext_container
    ])

    return LaunchDescription([
        params_arg, node_name_arg, input_topic_arg, output_topic_arg, startup_state_arg,
        composable_node_container_arg, container_group
    ])
