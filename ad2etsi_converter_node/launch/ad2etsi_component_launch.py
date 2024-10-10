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
        get_package_share_directory("ad2etsi_converter_node"), "config",
        LaunchConfiguration('params')
    ])

    node_name_arg = DeclareLaunchArgument('node_name', default_value='ad2etsi_converter_node')

    cam_in_arg = DeclareLaunchArgument('cam_in', default_value='~/cam_in')
    cam_out_arg = DeclareLaunchArgument('cam_out', default_value='~/cam_out')
    egodata_in_arg = DeclareLaunchArgument('egodata_in', default_value='~/egodata_in')
    egodata_out_arg = DeclareLaunchArgument('egodata_out', default_value='~/egodata_out')
    cpm_in_arg = DeclareLaunchArgument('cpm_in', default_value='~/cpm_in')
    cpm_out_arg = DeclareLaunchArgument('cpm_out', default_value='~/cpm_out')
    objectlist_in_arg = DeclareLaunchArgument('objectlist_in', default_value='~/objectlist_in')
    objectlist_out_arg = DeclareLaunchArgument('objectlist_out', default_value='~/objectlist_out')
    
    startup_state_arg = DeclareLaunchArgument('startup_state', default_value='None')

    composable_node_container_arg = DeclareLaunchArgument('composable_node_container', default_value='own')

    composable_node = ComposableNode(
        package='ad2etsi_converter_node',
        plugin='ad2etsi::'
        'ConverterNode',
        name=LaunchConfiguration('node_name'),
        parameters=[config],
        remappings=[('~/cam_in', LaunchConfiguration('cam_in')),
                    ('~/cam_out', LaunchConfiguration('cam_out')),
                    ('~/egodata_in', LaunchConfiguration('egodata_in')),
                    ('~/egodata_out', LaunchConfiguration('egodata_out')),
                    ('~/cpm_in', LaunchConfiguration('cpm_in')),
                    ('~/cpm_out', LaunchConfiguration('cpm_out')),
                    ('~/objectlist_in', LaunchConfiguration('objectlist_in')),
                    ('~/objectlist_out', LaunchConfiguration('objectlist_out'))],
        extra_arguments=[{
            'use_intra_process_comms': True
        }])

    own_container = ComposableNodeContainer(
        name='ad2etsi_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[composable_node],
        output='screen',
        emulate_tty=True,
        condition=LaunchConfigurationEquals('composable_node_container', 'own'))

    ext_container = LoadComposableNodes(
        target_container=LaunchConfiguration('composable_node_container'),
        composable_node_descriptions=[composable_node],
        condition=LaunchConfigurationNotEquals('composable_node_container',
                                               'own'))

    container_group = GroupAction(actions=[
        SetParameter(name='startup_state',
                     value=LaunchConfiguration('startup_state'),
                     condition=LaunchConfigurationNotEquals(
                         'startup_state', "None")), own_container, ext_container
    ])

    return LaunchDescription([
        params_arg, node_name_arg, cam_in_arg, cam_out_arg, egodata_in_arg,
        egodata_out_arg, cpm_in_arg, cpm_out_arg, objectlist_in_arg,
        objectlist_out_arg, startup_state_arg, composable_node_container_arg,
        container_group
    ])
