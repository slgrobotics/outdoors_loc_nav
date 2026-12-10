from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from pathlib import Path

#
# Outdoors localization: NavSat Transform + EKF (GPS + Odom + IMU) launch file.
#
# GPS-to-Map Frame Transformation:
#   The primary purpose is to convert global GPS coordinates into the robot's local map frame.
#   The Transform node needs the odometry pose estimate to know the robot's position
#   relative to its starting point in the map frame.
# Estimating Distance and Position:
#   By fusing the odometry with the IMU heading, navsat_transform_node can accurately
#   calculate the robot's pose in the local frame, even before a GPS fix is received.
#   This allows it to track the robot's movement from the start.
# Providing a Global Position Estimate:
#   Once the Transform node has a GPS fix, the node uses the IMU's heading and
#   the odometry's position to transform the raw GPS coordinates into the local map frame.
# Fusing into State Estimation:
#   The output is an odometry message that contains the fused position in the map frame,
#   which is then sent back to the state estimation node (like ekf_filter_node_navsat)
#   to update the robot's global position estimate. 
#

def generate_launch_description():

    namespace = LaunchConfiguration('namespace', default='')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    global_ekf_publish_tf = LaunchConfiguration('global_ekf_publish_tf')
    navsat_transform_params_file = LaunchConfiguration('navsat_transform_params_file')
    ekf_navsat_params_file = LaunchConfiguration('ekf_navsat_params_file')

    pkg = FindPackageShare('outdoors_loc_nav').find('outdoors_loc_nav')
    params = Path(pkg) / 'params'

    return LaunchDescription([

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'
        ),

        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Top-level namespace for multi-robot deployment'
        ),

        DeclareLaunchArgument(
            'global_ekf_publish_tf',
            default_value='true',
            description='Publish global EKF map -> odom TF; disable when Cartographer owns it'
        ),

        DeclareLaunchArgument(
            'navsat_transform_params_file',
            default_value=str(params / 'navsat_transform.yaml'),
            description='YAML parameter file for navsat_transform_node'
        ),

        DeclareLaunchArgument(
            'ekf_navsat_params_file',
            default_value=str(params / 'ekf_navsat_params.yaml'),
            description='YAML parameter file for the global EKF'
        ),

        LogInfo(msg=[
            '============ [outdoors_loc_nav]  starting navsat + EKF  namespace="', namespace,
            '"  use_sim_time=', use_sim_time,
            '  navsat_transform_params_file=', navsat_transform_params_file,
            '  ekf_navsat_params_file=', ekf_navsat_params_file,
        ]),

        # -------------------------------
        # NavSat → map/odom alignment
        # -------------------------------
        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform',
            namespace=PathJoinSubstitution(['/', namespace]),
            output='screen',
            parameters=[navsat_transform_params_file,
                        {'use_sim_time': use_sim_time}],
            remappings=[
                ('/tf', 'tf'), ('/tf_static', 'tf_static'),
                ('imu', 'imu/data'),                # sensor IMU input
                ('gps/fix', 'gps/fix'),             # raw GPS fix
                ('odometry/filtered', 'odometry/global'),  # odom input. "local" here will cause slow drift from initial position
                ("odometry/gps", "odometry/gps"),   # output odom aligned to GPS
                ('gps/filtered', 'gps/filtered')    # output filtered GPS
            ]
        ),

        # -------------------------------
        # EKF (GPS + Odom + IMU)
        #
        # Note: the other EKF node (ekf_filter_node_local) must be run by the main robot package
        #       to fuse wheel odometry + IMU for local movement.
        # -------------------------------
        # robot_localization 4.x requires lifecycle configuration/activation.
        LifecycleNode(
            package='robot_localization',
            executable='ekf_node',
            autostart=True,
            name='ekf_filter_node_navsat',
            namespace=PathJoinSubstitution(['/', namespace]),
            output='screen',
            parameters=[ekf_navsat_params_file,
                        {'use_sim_time': use_sim_time,
                         'publish_tf': ParameterValue(global_ekf_publish_tf, value_type=bool)}],
            remappings=[
                ('/tf', 'tf'), ('/tf_static', 'tf_static'),
                ('odometry/filtered', 'odometry/global')
            ]
        ),
    ])
