from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import LaunchConfigurationNotEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# SIGINT to SIGTERM: one video_manager.STOP_GRACE_S of SIGINT grace, one more after SIGKILL, plus node teardown.
SIGTERM_TIMEOUT_S = 15.0
# SIGTERM to SIGKILL; the sum of both stays below the TimeoutStopSec of skydroid_bridge.service.
SIGKILL_TIMEOUT_S = 5.0
RELAY_PORT = '8554'


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_dir', default_value='',
                              description='config folder with node.yaml and cameras/; '
                                          '~/.config/skydroid_bridge by default'),
        DeclareLaunchArgument('relay_port', default_value=RELAY_PORT,
                              description='RTSP relay port'),
        DeclareLaunchArgument('control_socket', default_value='',
                              description='control socket path; the standard location by default'),
        SetEnvironmentVariable('SKYDROID_RELAY_PORT', LaunchConfiguration('relay_port')),
        SetEnvironmentVariable('SKYDROID_CONTROL_SOCKET', LaunchConfiguration('control_socket'),
                               condition=LaunchConfigurationNotEquals('control_socket', '')),
        Node(
            package='skydroid_cam_bridge',
            executable='skydroid_cam_bridge',
            name='skydroid_cam_bridge',
            parameters=[{'config_dir': LaunchConfiguration('config_dir')}],
            output='screen',
            sigterm_timeout=str(SIGTERM_TIMEOUT_S),
            sigkill_timeout=str(SIGKILL_TIMEOUT_S),
        ),
    ])
