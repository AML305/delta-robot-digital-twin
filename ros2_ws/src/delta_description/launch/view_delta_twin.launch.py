"""Launch CAD mesh Digital Twin visualization, without joint_state_publisher_gui.

Place in delta_description/launch. Run after colcon build + source install/setup.bash.
Original URDF stays unchanged; mesh joints in twin URDF are all TF-driven.
"""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('delta_description'))
    urdf = (share / 'urdf/delta_robot_twin.urdf').read_text(encoding='utf-8')
    # DELTA_WS must point to <repo>/ros2_ws (contains tools/delta_twin_tf.py).
    ws = Path(os.environ.get('DELTA_WS', str(Path.home() / 'robot-delta-digital-twin' / 'ros2_ws')))
    tf_script = ws / 'tools' / 'delta_twin_tf.py'
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'use_sim_time': False}],
             output='screen'),
        ExecuteProcess(cmd=['python3', str(tf_script), '--ros-args', '-p', 'demo:=false'],
                       output='screen'),
        Node(package='rviz2', executable='rviz2', output='screen'),
    ])
