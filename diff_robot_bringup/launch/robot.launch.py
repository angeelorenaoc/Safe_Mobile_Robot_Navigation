#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    # ------------------------------------------------------------
    # RealSense
    # ------------------------------------------------------------
    realsense = ExecuteProcess(
        cmd=[
            'ros2',
            'launch',
            'realsense2_camera',
            'rs_launch.py',
            'enable_accel:=true',
            'enable_gyro:=true',
            'unite_imu_method:=2'
        ],
        output='screen'
    )

    # ------------------------------------------------------------
    # micro-ROS Agent (Docker) Este se puede eliminar
    # ------------------------------------------------------------
    microros = ExecuteProcess(
        cmd=[
            'docker',
            'run',
            '-it',
            '--rm',
            '--device=/dev/ttyACM0',
            '-v',
            '/dev:/dev',
            'microros/micro-ros-agent:jazzy',
            'serial',
            '--dev',
            '/dev/ttyACM0',
            '-b',
            '921600'
        ],
        output='screen'
    )

    # ------------------------------------------------------------
    # Publicar reset
    # ------------------------------------------------------------
    reset = ExecuteProcess(
        cmd=[
            'ros2',
            'topic',
            'pub',
            '--once',
            '/reset',
            'std_msgs/msg/Bool',
            '{data: true}'
        ],
        output='screen'
    )

    # ------------------------------------------------------------
    # Nodo de optimización
    # ------------------------------------------------------------
    optimizer = Node(
        package='opti_diff_robot',
        executable='cbf_clf_opti',
        name='cbf_clf_opti',
        output='screen'
    )

    # ------------------------------------------------------------
    # Nodo de fusión de sensores
    # ------------------------------------------------------------
    #sensor_fusion = Node(
    #     package='sfl_diff_robot',
    #     executable='sfl_node',
    #    name='slf_node',
    #    output='screen'
    # )

    sensor_fusion = Node(
        package='kalman_diff_robot',
        executable='sfnode_linear',
        name='sfnode_linear',
        output='screen'
    )

    return LaunchDescription([

        realsense,

        TimerAction(
            period=1.0,
            actions=[microros]
        ),

        TimerAction(
            period=3.0,
            actions=[reset]
        ),

        TimerAction(
            period=4.0,
            actions=[optimizer]
        ),

        TimerAction(
            period=4.2,
            actions=[sensor_fusion]
        ),
    ])