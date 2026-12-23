"""Optional P4 combined start. The existing navigation launcher stays untouched."""
from pathlib import Path
import sys
from launch import LaunchDescription
from launch.actions import ExecuteProcess, EmitEvent, LogInfo
from launch.events import Shutdown


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    nav = ExecuteProcess(
        cmd=['bash', str(root / 'scripts/p4_navigation.sh')],
        cwd=str(root), output='screen',
        on_exit=[EmitEvent(event=Shutdown(reason='P4 Nav2 exited'))])
    corner = ExecuteProcess(
        cmd=[sys.executable, '-u', str(root / 'scripts/p4_corner_speed.py'), 'run'],
        cwd=str(root), output='screen',
        on_exit=[LogInfo(msg='[P4] Corner node exited. Check navigation before another goal.')])
    return LaunchDescription([nav, corner])
