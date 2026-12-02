"""Gripper + demo GUI in one command.

  ros2 launch dxl_gripper demo.launch.py                    # real gripper, 400 mA
  ros2 launch dxl_gripper demo.launch.py goal_current:=300
  ros2 launch dxl_gripper demo.launch.py use_mock_hardware:=true   # no motors

Closing the GUI window shuts everything down (torque OFF: a held object is released).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    goal_current = LaunchConfiguration('goal_current')
    use_mock = LaunchConfiguration('use_mock_hardware')
    gripper = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('dxl_gripper'), 'launch', 'gripper.launch.py'])),
        launch_arguments={'goal_current': goal_current, 'use_mock_hardware': use_mock}.items(),
    )
    gui = Node(
        package='dxl_gripper',
        executable='gripper_gui',
        parameters=[{'goal_current': ParameterValue(goal_current, value_type=int)}],
        output='screen',
        on_exit=Shutdown(reason='gripper GUI closed'),
    )
    return LaunchDescription([
        DeclareLaunchArgument('goal_current', default_value='400',
                              description='grip force cap [mA]'),
        DeclareLaunchArgument('use_mock_hardware', default_value='false'),
        gripper,
        gui,
    ])
