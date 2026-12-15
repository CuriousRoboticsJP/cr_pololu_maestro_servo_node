# Drive the CR Hand and show it in RViz in the same pose.
#
# cr_servo_node sends /hand_command to the hand and publishes the actuator
# strokes on actuator_states. cr_hand_coupling (CRHand_URDF_description) turns
# them into all joint angles on joint_states, and robot_state_publisher and
# RViz show the model.
#
#   ros2 launch cr_pololu_maestro_servo_node cr_hand.launch.py
#   ros2 launch cr_pololu_maestro_servo_node cr_hand.launch.py use_device:=false

"""Launch the CR Hand servo node with the RViz view of the hand model."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    servo_share = get_package_share_directory('cr_pololu_maestro_servo_node')
    hand_share = get_package_share_directory('CRHand_URDF_description')

    params_file = LaunchConfiguration('params_file')
    use_device = LaunchConfiguration('use_device')
    rviz = LaunchConfiguration('rviz')

    args = [
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(servo_share, 'config', 'cr_hand_servo.yaml'),
            description='Channel order and actuator calibration'),
        DeclareLaunchArgument(
            'use_device', default_value='true',
            description='false: run without the Pololu Maestro (try the view without the hand)'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Start RViz'),
    ]

    servo_node = Node(
        package='cr_pololu_maestro_servo_node',
        executable='cr_servo_node',
        name='CR_Servo_Node',
        parameters=[params_file,
                    {'use_device': ParameterValue(use_device, value_type=bool)}],
        output='screen',
    )

    coupling_node = Node(
        package='CRHand_URDF_description',
        executable='cr_hand_coupling',
        name='cr_hand_coupling',
        parameters=[{'mode': 'joint_states'}],
    )

    xacro_file = os.path.join(hand_share, 'urdf', 'CRHand_URDF.xacro')
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': ParameterValue(
            Command(['xacro ', xacro_file]), value_type=str)}],
    )

    rviz_node = Node(
        condition=IfCondition(rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(hand_share, 'config', 'display.rviz')],
        output='screen',
    )

    return LaunchDescription(args + [
        servo_node,
        coupling_node,
        robot_state_publisher_node,
        rviz_node,
    ])
