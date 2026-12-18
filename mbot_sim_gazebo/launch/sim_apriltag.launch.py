"""
AprilTag pipeline for the sim: the robot's mbot_vision apriltag.launch.py without camera_ros.

On the robot, mbot_vision/launch/apriltag.launch.py starts camera_ros and then
image_proc rectify_node and apriltag_ros apriltag_node. In the sim the camera
images come from Gazebo (sim_bringup.launch.py camera:=true), so this file
starts only the two downstream nodes, with the same names, remappings and the
same mbot_vision tag configuration. Outputs: /image_rect, /detections and TF
camera -> tag frames, as on the robot.

It also starts tag_markers, which draws each detection (outline, axes and id)
on /sim/tag_markers for the sim's RViz layouts.
"""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    apriltag_config = PathJoinSubstitution(
        [FindPackageShare('mbot_vision'), 'config', 'tags_custom48h12.yaml'])

    rectify_node = Node(
        package='image_proc',
        executable='rectify_node',
        name='rectify_node',
        remappings=[
            ('image', '/camera/image_raw'),
            ('camera_info', '/camera/camera_info'),
        ],
        output='screen')

    apriltag_node = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag_node',
        parameters=[apriltag_config],
        remappings=[
            ('image_rect', '/image_rect'),
            ('camera_info', '/camera/camera_info'),
        ],
        output='screen')

    tag_markers_node = Node(
        package='mbot_sim_gazebo',
        executable='tag_markers',
        name='tag_markers',
        parameters=[apriltag_config],
        remappings=[('tag_markers', '/sim/tag_markers')],
        output='screen')

    return LaunchDescription([rectify_node, apriltag_node, tag_markers_node])
