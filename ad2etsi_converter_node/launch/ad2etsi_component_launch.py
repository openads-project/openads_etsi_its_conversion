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
        get_package_share_directory('ad2etsi_converter_node'), 'config',
        LaunchConfiguration('params')
    ])
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='False')

    node_name_arg = DeclareLaunchArgument('node_name', default_value='ad2etsi_converter_node')
    namespace_arg = DeclareLaunchArgument('namespace', default_value='')

    cam_in_arg = DeclareLaunchArgument('cam_in', default_value='~/cam_in')
    cam_out_arg = DeclareLaunchArgument('cam_out', default_value='~/cam_out')
    ego_data_in_arg = DeclareLaunchArgument('ego_data_in', default_value='~/ego_data_in')
    ego_data_out_arg = DeclareLaunchArgument('ego_data_out', default_value='~/ego_data_out')
    cpm_in_arg = DeclareLaunchArgument('cpm_in', default_value='~/cpm_in')
    cpm_out_arg = DeclareLaunchArgument('cpm_out', default_value='~/cpm_out')
    object_list_in_arg = DeclareLaunchArgument('object_list_in', default_value='~/object_list_in')
    object_list_out_arg = DeclareLaunchArgument('object_list_out', default_value='~/object_list_out')

    startup_state_arg = DeclareLaunchArgument('startup_state', default_value='None')

    composable_node_container_arg = DeclareLaunchArgument('composable_node_container', default_value='own')

    composable_node = ComposableNode(
        package='ad2etsi_converter_node',
        plugin='ad2etsi::'
        'ConverterNode',
        name=LaunchConfiguration('node_name'),
        namespace=LaunchConfiguration('namespace'),
        parameters=[config],
        remappings=[('~/cam_in', LaunchConfiguration('cam_in')),
                    ('~/cam_out', LaunchConfiguration('cam_out')),
                    ('~/ego_data_in', LaunchConfiguration('ego_data_in')),
                    ('~/ego_data_out', LaunchConfiguration('ego_data_out')),
                    ('~/cpm_in', LaunchConfiguration('cpm_in')),
                    ('~/cpm_out', LaunchConfiguration('cpm_out')),
                    ('~/object_list_in', LaunchConfiguration('object_list_in')),
                    ('~/object_list_out', LaunchConfiguration('object_list_out'))],
        extra_arguments=[{
            'use_intra_process_comms': True
        }])

    own_container = ComposableNodeContainer(
        name='ad2etsi_container',
        namespace=LaunchConfiguration('namespace'),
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
                         'startup_state', 'None')), own_container, ext_container
    ])

    return LaunchDescription([
        params_arg, node_name_arg, namespace_arg, cam_in_arg, cam_out_arg,
        ego_data_in_arg, ego_data_out_arg, cpm_in_arg, cpm_out_arg,
        object_list_in_arg, object_list_out_arg, startup_state_arg,
        use_sim_time_arg, SetParameter(name='use_sim_time',
                                       value=LaunchConfiguration('use_sim_time')),
        composable_node_container_arg, container_group
    ])
