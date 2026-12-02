from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# Launch arguments forwarded verbatim to the xacro (see urdf/dxl_gripper.urdf.xacro for meaning)
XACRO_ARGS = {
    'port_name': '/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FT7WB92T-if00-port0',
    'baud_rate': '57600',
    'use_mock_hardware': 'false',
    'single_motor': 'false',
    'dxl_series': 'xc330',
    'goal_current': '400',
    'dxl1_id': '1',
    'dxl2_id': '2',
    'dxl1_drive_mode': '1',
    'dxl2_drive_mode': '0',
    'dxl1_homing_offset': '1158',
    'dxl2_homing_offset': '-1154',
    'min_position_limit': '0',
    'max_position_limit': '4095',
    'pwm_limit': '300',
    'profile_velocity': '50',
    'profile_acceleration': '20',
}


def generate_launch_description():
    pkg_share = FindPackageShare('dxl_gripper')

    xacro_cmd = [
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([pkg_share, 'urdf', 'dxl_gripper.urdf.xacro']),
    ]
    for name in XACRO_ARGS:
        xacro_cmd += [f' {name}:=', LaunchConfiguration(name)]
    robot_description = {'robot_description': ParameterValue(Command(xacro_cmd), value_type=str)}

    controllers = PathJoinSubstitution([pkg_share, 'config', 'controllers.yaml'])

    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in XACRO_ARGS.items()],
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[robot_description],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[controllers],
            remappings=[('~/robot_description', '/robot_description')],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', 'gripper_controller'],
        ),
    ])
