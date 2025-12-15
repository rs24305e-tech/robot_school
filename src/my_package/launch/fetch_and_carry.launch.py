from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    # --- 0. new_wheel_control（即時起動） ---
    wheel = Node(
        package='my_package',
        executable='new_wheel_control',
        output='screen'
    )

    # --- 1. dxl_one（15秒後） ---
    dxl = TimerAction(
        period=15.0,
        actions=[
            Node(
                package='my_package',
                executable='dxl_one',
                output='screen',
                parameters=[
                    {'port': '/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTA2W8BP-if00-port0'},
                    {'baud': 57600},
                    {'id': 1},
                    {'joint_name': 'joint1'},
                    {'use_hw_profile': True},
                    {'max_vel_deg_s': 90.0},
                    {'max_acc_deg_s2': 360.0},
                ]
            )
        ]
    )

    # --- 2. braccio_ik_solver（+5秒 → 計20秒） ---
    braccio = TimerAction(
        period=20.0,
        actions=[
            Node(
                package='my_package',
                executable='braccio_ik_solver',
                output='screen'
            )
        ]
    )

    # --- 3. oakd_pub（+5秒 → 計25秒） ---
    oakd_pub = TimerAction(
        period=25.0,
        actions=[
            Node(
                package='my_package',
                executable='oakd_pub',
                output='screen'
            )
        ]
    )

    # --- 4. oakd_sub_yolo（+5秒 → 計30秒） ---
    yolo = TimerAction(
        period=30.0,
        actions=[
            Node(
                package='my_package',
                executable='oakd_sub_yolo',
                output='screen'
            )
        ]
    )

    # --- 5. oakd_sub_yolo_depth_yfront（+5秒 → 計35秒） ---
    yfront = TimerAction(
        period=35.0,
        actions=[
            Node(
                package='my_package',
                executable='oakd_sub_yolo_depth_yfront',
                output='screen'
            )
        ]
    )

    return LaunchDescription([
        wheel,
        dxl,
        braccio,
        oakd_pub,
        yolo,
        yfront,
    ])
