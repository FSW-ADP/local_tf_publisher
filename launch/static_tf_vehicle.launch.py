"""Static transforms of the vehicle body, one set per ADS instance.

The rear axle (local/position) is the reference point. Frame names are prefixed with the
namespace (e.g. "<namespace>/base_link").

    ros2 launch local_tf_publisher static_tf_vehicle.launch.py namespace:=<ns> \\
        wheel_base:=2.94 front_bumper:=3.62 rear_bumper:=0.88
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def static_tf_node(namespace, name, x, y, z, yaw, pitch, roll, parent, child):
    prefix = namespace.strip('/') + '/' if namespace.strip('/') else ''
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=name,
        namespace=namespace,
        arguments=[
            '--x', str(x), '--y', str(y), '--z', str(z),
            '--yaw', str(yaw), '--pitch', str(pitch), '--roll', str(roll),
            '--frame-id', prefix + parent, '--child-frame-id', prefix + child,
        ],
    )


def launch_setup(context, *args, **kwargs):
    def value(name):
        return float(context.perform_substitution(LaunchConfiguration(name)))

    namespace = context.perform_substitution(LaunchConfiguration('namespace'))
    wheel_base = value('wheel_base')
    front_bumper = value('front_bumper')
    rear_bumper = value('rear_bumper')

    # name, x, y, z, yaw, pitch, roll, parent frame, child frame
    transforms = [
        # base_link -> local/position (rear axle) is published by the local_tf_publisher node itself
        ('tf_path_integral', 0, 0, 0, 0, 0, 0, 'base_link', 'path_integral'),     # mpc calculation
        ('tf_front_axle', wheel_base, 0, 0, 0, 0, 0, 'local/position', 'front_axle'),
        ('tf_front_bumper', front_bumper, 0, 0, 0, 0, 0, 'local/position', 'front_bumper'),
        ('tf_back_bumper', -rear_bumper, 0, 0, 0, 0, 0, 'local/position', 'back_bumper'),
    ]
    return [static_tf_node(namespace, *t) for t in transforms]


def generate_launch_description():
    os.environ['RCUTILS_CONSOLE_OUTPUT_FORMAT'] = '{time} [{name}] [{severity}] {message}'
    return LaunchDescription([
        DeclareLaunchArgument('namespace', description='Namespace of the vehicle'),
        DeclareLaunchArgument('wheel_base', description='Rear axle -> front axle [m]'),
        DeclareLaunchArgument('front_bumper', description='Rear axle -> front bumper [m]'),
        DeclareLaunchArgument('rear_bumper', description='Rear axle -> rear bumper [m], positive'),
        OpaqueFunction(function=launch_setup),
    ])
