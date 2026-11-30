"""Start the Nav2 stack and sensor-only online exploration nodes."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess
from launch.events import Shutdown
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(__file__).resolve().parent
    parameters = str(root / 'nav_params.yaml')
    actions = [
        ExecuteProcess(cmd=['python3', str(root / 'nav_map.py'), '--ros-args', '-p', 'use_sim_time:=true'], output='screen',
                       on_exit=[EmitEvent(event=Shutdown(reason='Online mapper exited'))]),
        ExecuteProcess(cmd=['python3', str(root / 'nav_supervisor.py'), '--ros-args', '-p', 'use_sim_time:=true'], output='screen',
                       on_exit=[EmitEvent(event=Shutdown(reason='Navigation supervisor exited'))]),
    ]
    for package, executable in [
        ('nav2_controller', 'controller_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
    ]:
        # Humble resolves action names into three services and two topics before
        # applying ordinary ROS remappings. Remap the complete endpoints.
        remappings = []
        if package == 'nav2_bt_navigator':
            remappings = [
                (f'{action}/_action/{endpoint}', f'/nav2/{action}/_action/{endpoint}')
                for action in ('navigate_to_pose', 'navigate_through_poses')
                for endpoint in ('send_goal', 'get_result', 'cancel_goal', 'feedback', 'status')
            ]
        actions.append(Node(package=package, executable=executable, name=executable,
                            output='screen', parameters=[parameters], remappings=remappings,
                            on_exit=[EmitEvent(event=Shutdown(reason=f'{executable} exited'))]))
    actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                        name='lifecycle_manager_navigation', output='screen', parameters=[parameters],
                        on_exit=[EmitEvent(event=Shutdown(reason='Lifecycle manager exited'))]))
    return LaunchDescription(actions)
