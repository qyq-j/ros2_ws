from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='seeker_camera_rgb',
            executable='seeker_pipe_rgb',
            name='seeker_camera',
            output='screen',
            parameters=[{
                'device': 'auto',
                'width': 1088,
                'height': 5120,
                'cams': 4,
                'scale': 0.5,
                'publish_rate': 10.0,
                'backend': 'opencv',
                'reliable_output': True,
                'topic_prefix': '/fisheye',
                'cam_names': ['left', 'right', 'bright', 'bleft'],
            }],
        )
    ])
