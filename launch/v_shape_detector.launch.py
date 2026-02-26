from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='v_shape_detector',
            executable='v_shape_detector_node',
            name='v_shape_detector',
            output='screen',
            parameters=[{
                # Shape detection
                'target_angle': 120.0,
                'angle_tolerance': 10.0,
                'max_intersection_ext': 0.3,

                # Arm filters
                'min_arm_length': 0.15,
                'max_arm_length': 2.0,
                'arm_length_ratio_max': 3.0,

                # Vertex distance filters
                'min_vertex_distance': 0.1,
                'max_vertex_distance': 3.0,

                # TF / output
                'output_frame': 'map',
                'child_frame': 'v_shape_vertex',
                'tf_timeout': 0.1,

                # Stability / filter
                'detection_timeout': 0.5,
                'position_filter_alpha': 0.0,
                'publish_markers': True,
            }],
            remappings=[
                ('line_segments', '/line_segments'),
            ],
        )
    ])
