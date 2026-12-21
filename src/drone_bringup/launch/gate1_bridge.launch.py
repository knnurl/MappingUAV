# filepath: src/drone_bringup/launch/gate1_bridge.launch.py
"""Gate 1: bring up the Micro XRCE-DDS agent on the Pixhawk 6C TELEM2 serial link.

Wiring: Pixhawk TELEM2 <-> FTDI USB-serial cable (3.3 V, TX->RX crossed, common GND),
the default serial_dev below (cable replaced 2026-10; Gate 1 used FTCKEJ6W). The Jetson
40-pin UART (/dev/ttyTHS1) was silent at Gate 1. Override serial_dev for another adapter.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    serial_dev = LaunchConfiguration('serial_dev')
    baud = LaunchConfiguration('baud')

    return LaunchDescription([
        DeclareLaunchArgument('serial_dev', default_value='/dev/serial/by-id/usb-FTDI_TTL232RG-VSW3V3_FTADW2E6-if00-port0'),
        DeclareLaunchArgument('baud', default_value='921600'),

        ExecuteProcess(
            cmd=['MicroXRCEAgent', 'serial',
                 '--dev', serial_dev,
                 '-b', baud],
            name='micro_xrce_agent',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
    ])
