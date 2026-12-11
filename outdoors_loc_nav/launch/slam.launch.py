"""Launch SLAM Toolbox and its scan relay with a shared parameter file."""

from pathlib import Path
from tempfile import TemporaryDirectory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
    OpaqueFunction, RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushROSNamespace, SetRemap
from launch_ros.substitutions import FindPackageShare
import yaml


def _launch_slam(context):
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    namespace = namespace or context.launch_configurations.get('ros_namespace', '').strip('/')
    node_prefix = f'/{namespace}/' if namespace else '/'
    use_sim_time = LaunchConfiguration('use_sim_time')
    source = Path(LaunchConfiguration('slam_params_file').perform(context)).expanduser()
    params = yaml.safe_load(source.read_text(encoding='utf-8'))
    sections = {}
    for node_name in ('slam_toolbox', 'scan_relay'):
        for selector in (f'{node_prefix}{node_name}', f'/**/{node_name}', node_name):
            if selector in params:
                sections[node_name] = params.pop(selector)['ros__parameters']
                break
    slam = sections.get('slam_toolbox')
    if slam is None:
        raise ValueError(f'{source} needs a slam_toolbox parameter section')

    # Older robot YAMLs specify the raw scan topic in the SLAM Toolbox section.
    relay = sections.get('scan_relay', {
        'input_topic': slam.get('scan_topic', 'scan'),
        'output_topic': 'scan_relay',
    })
    relay['mapping_range_m'] = float(slam['max_laser_range'])
    slam['scan_topic'] = relay['output_topic']
    map_file = LaunchConfiguration('map').perform(context)
    if map_file:
        slam['map_file_name'] = map_file
    params[f'{node_prefix}scan_relay'] = {'ros__parameters': relay}
    params[f'{node_prefix}slam_toolbox'] = {'ros__parameters': slam}

    temp_dir = TemporaryDirectory(prefix='outdoors_loc_nav_slam_')
    prepared_params = Path(temp_dir.name) / 'slam_toolbox_params.yaml'
    prepared_params.write_text(yaml.safe_dump(params), encoding='utf-8')
    return [
        RegisterEventHandler(OnShutdown(
            on_shutdown=lambda event, launch_context: temp_dir.cleanup()
        )),
        GroupAction([
            PushROSNamespace(node_prefix.rstrip('/') or '/'),
            SetRemap(src='/tf', dst='tf'),
            SetRemap(src='/tf_static', dst='tf_static'),
            Node(
                package='outdoors_loc_nav',
                executable='slam_scan_relay',
                name='scan_relay',
                output='screen',
                parameters=[str(prepared_params), {'use_sim_time': use_sim_time}],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'
                ])),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'slam_params_file': str(prepared_params),
                }.items(),
            ),
        ]),
    ]


def generate_launch_description():
    """Declare SLAM launch arguments and prepare parameters at launch time."""
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='', description='Namespace for SLAM'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('map', default_value='', description='Optional serialized pose graph'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('outdoors_loc_nav'), 'params', 'slam_toolbox_params.yaml'
            ]),
            description='Shared YAML parameter file for SLAM Toolbox and the scan relay',
        ),
        OpaqueFunction(function=_launch_slam),
    ])
