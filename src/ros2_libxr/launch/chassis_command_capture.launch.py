"""Isolated, hardware-free navigation wire capture for chassis-state replay."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="ros2_libxr", executable="chassis_command_capture",
             output="screen", parameters=[{
                 "odom_topic": "/chassis/odom",
                 "odom_frame": "camera_init",
                 "chassis_frame": "base_link",
             }]),
    ])
