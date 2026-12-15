#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution

from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix


def multisense_setup(context, *args, **kwargs):
    # Resolve LaunchConfiguration values that we need as Python strings
    ip = LaunchConfiguration('ip_address').perform(context)
    namespace = LaunchConfiguration('namespace').perform(context)
    sensor = LaunchConfiguration('sensor').perform(context)

    # Keep these as substitutions; ParameterValue will coerce them
    mtu = LaunchConfiguration('mtu')
    reconnect = LaunchConfiguration('reconnect')
    reconnect_timeout_s = LaunchConfiguration('reconnect_timeout_s')
    publish_static_tf = LaunchConfiguration('publish_static_tf')

    # Params file: normalize and fail loudly if user provided a bad path
    params_file = LaunchConfiguration('params_file').perform(context).strip()
    if params_file:
        params_file = os.path.abspath(os.path.expanduser(params_file))
        if not os.path.isfile(params_file):
            raise RuntimeError( # Use RuntimeError for portability across distros
                f"params_file was provided but does not exist: '{params_file}'. "
                "Pass a valid path, e.g. params_file:=/absolute/path/to/params.yaml"
            )
        print(f"[multisense_launch] Using params_file: {params_file}")

    # Inline parameters (these are always applied)
    params = {
        'sensor_ip': ip,
        'sensor_mtu': ParameterValue(mtu, value_type=int),
        'tf_prefix': namespace,
        'reconnect': ParameterValue(reconnect, value_type=bool),
        'reconnect_timeout_s': ParameterValue(reconnect_timeout_s, value_type=int),
        'publish_static_tf': ParameterValue(publish_static_tf, value_type=bool),
    }

    parameters = ([params_file, params] if params_file else [params])

    if IfCondition(LaunchConfiguration('use_composition')).evaluate(context):
        if IfCondition(reconnect).evaluate(context):
            raise RuntimeError('reconnect:=true requires the standalone driver (use_composition:=false)')

        return [ComposableNodeContainer(
            package='rclcpp_components',
            executable='component_container',
            name='multisense_container',
            namespace=namespace,
            output='screen',
            composable_node_descriptions=[ComposableNode(
                package='multisense_ros',
                plugin='multisense_ros::MultiSense',
                name='sensor',
                namespace=namespace,
                parameters=parameters,
                extra_arguments=[{
                    'use_intra_process_comms': ParameterValue(
                        LaunchConfiguration('use_intra_process_comms'), value_type=bool),
                }],
            )],
        )]

    node_args = {
        'package': 'multisense_ros',
        'executable': 'ros_driver',
        'output': 'screen',
        'namespace': namespace,
    }

    # Apply YAML first, then inline params (inline can override YAML on key conflicts)
    node_args['parameters'] = parameters

    nodes = []
    if sensor.upper() not in ('T6', 'STT6', 'T8', 'STT8'):
        nodes.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            condition=IfCondition(LaunchConfiguration('launch_robot_state_publisher')),
            parameters=[{
                'robot_description': Command([
                    PathJoinSubstitution([FindPackagePrefix('xacro'), 'bin', 'xacro']),
                    ' ',
                    PathJoinSubstitution([
                        get_package_share_directory('multisense_ros'),
                        'urdf',
                        sensor,
                        'standalone.urdf.xacro'
                    ]),
                    ' ',
                    'name:=', namespace,
                ])
            }]
        ))

    nodes.append(Node(**node_args))
    return nodes


def generate_launch_description():
    sensor = DeclareLaunchArgument(
        name='sensor',
        default_value='S21',
        description='MultiSense model for the robot description. '
                    'S21, SL, S7, S7S, S27, S30, KS21, KS21i, T6 (STT6), T8 (STT8)'
    )

    namespace = DeclareLaunchArgument(
        name='namespace',
        default_value='multisense',
        description='Namespace for this MultiSense instance'
    )

    mtu = DeclareLaunchArgument(
        name='mtu',
        default_value='1500',
        description='Sensor MTU'
    )

    ip_address = DeclareLaunchArgument(
        name='ip_address',
        default_value='10.66.171.21',
        description='Sensor IP address'
    )

    launch_robot_state_publisher = DeclareLaunchArgument(
        name='launch_robot_state_publisher',
        default_value='true',  # use lowercase for launch boolean parsing
        description='Launch the robot_state_publisher for stereo models'
    )

    reconnect = DeclareLaunchArgument(
        name='reconnect',
        default_value='false',  # use lowercase for launch boolean parsing
        description='Reconnect on camera issues'
    )

    reconnect_timeout_s = DeclareLaunchArgument(
        name='reconnect_timeout_s',
        default_value='5',
        description='Timeout in seconds before the driver configures a reconnect'
    )

    publish_static_tf = DeclareLaunchArgument(
        name='publish_static_tf',
        default_value='true',  # use lowercase for launch boolean parsing
        description='Publish static TF for camera optical frames from MultiSense calibration'
    )

    use_composition = DeclareLaunchArgument(
        name='use_composition',
        default_value='false',
        description='Load the driver in a component container'
    )

    use_intra_process_comms = DeclareLaunchArgument(
        name='use_intra_process_comms',
        default_value='true',
        description='Enable intra-process communication when use_composition is true'
    )

    # Declare params_file ONCE (no duplicates)
    params_file_arg = DeclareLaunchArgument(
        name='params_file',
        default_value='',
        description='Optional path to a YAML parameter file'
    )

    return LaunchDescription([
        sensor,
        namespace,
        mtu,
        ip_address,
        launch_robot_state_publisher,
        reconnect,
        reconnect_timeout_s,
        publish_static_tf,
        use_composition,
        use_intra_process_comms,
        params_file_arg,
        OpaqueFunction(function=multisense_setup),
    ])
