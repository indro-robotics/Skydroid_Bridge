"""This launch file starts one skydroid_cam_video node for one stream."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('name', default_value='video_node'),
        DeclareLaunchArgument('url', default_value='rtsp://192.168.144.108:554/stream=1'),
        DeclareLaunchArgument('stream_encoding', default_value='h264'),
        DeclareLaunchArgument('output_encoding', default_value='bgr8'),
        DeclareLaunchArgument('camera_topic', default_value='camera'),
        DeclareLaunchArgument('frame_id', default_value='camera_frame'),
        DeclareLaunchArgument('camera_info_path', default_value=''),
        DeclareLaunchArgument('raw', default_value='true'),
        DeclareLaunchArgument('compressed', default_value='true'),
        DeclareLaunchArgument('max_fps', default_value='0.0'),
        DeclareLaunchArgument('reliable', default_value='false'),
        DeclareLaunchArgument('record_host', default_value='false'),
        DeclareLaunchArgument('record_dir', default_value=''),
        DeclareLaunchArgument('record_cap_dir', default_value=''),
        DeclareLaunchArgument('record_segment_s', default_value='60'),
        DeclareLaunchArgument('record_format', default_value='mp4'),
        DeclareLaunchArgument('record_min_free_mb', default_value='500'),
        DeclareLaunchArgument('record_dir_max_mb', default_value='0'),
    ]
    node = Node(
        package='skydroid_cam_video',
        executable='video_node',
        name=LaunchConfiguration('name'),
        output='screen',
        parameters=[{
            'url': LaunchConfiguration('url'),
            'stream_encoding': LaunchConfiguration('stream_encoding'),
            'output_encoding': LaunchConfiguration('output_encoding'),
            'camera_topic': LaunchConfiguration('camera_topic'),
            'frame_id': LaunchConfiguration('frame_id'),
            'camera_info_path': LaunchConfiguration('camera_info_path'),
            'publish_raw': ParameterValue(LaunchConfiguration('raw'), value_type=bool),
            'publish_compressed': ParameterValue(LaunchConfiguration('compressed'), value_type=bool),
            'max_fps': ParameterValue(LaunchConfiguration('max_fps'), value_type=float),
            'reliable': ParameterValue(LaunchConfiguration('reliable'), value_type=bool),
            'record_host': ParameterValue(LaunchConfiguration('record_host'), value_type=bool),
            'record_dir': LaunchConfiguration('record_dir'),
            'record_cap_dir': LaunchConfiguration('record_cap_dir'),
            'record_segment_s': ParameterValue(LaunchConfiguration('record_segment_s'), value_type=int),
            'record_format': LaunchConfiguration('record_format'),
            'record_min_free_mb': ParameterValue(
                LaunchConfiguration('record_min_free_mb'), value_type=int),
            'record_dir_max_mb': ParameterValue(
                LaunchConfiguration('record_dir_max_mb'), value_type=int),
        }],
    )
    return LaunchDescription(args + [node])
