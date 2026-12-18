"""starts slam and the mission nodes, the simulation must already be running"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = 'drone_mission'
NODES = ('planner', 'mission_manager', 'path_follower', 'safety_monitor',
         'obstacle_spawner')


def create_nodes(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    config = os.path.join(get_package_share_directory(PACKAGE), 'config')
    scenario = os.path.join(config, 'scenarios', argument('scenario') + '.yaml')
    if not os.path.isfile(scenario):
        raise RuntimeError(f"Немає сценарію {argument('scenario')}")
    parameters = [os.path.join(config, 'mission.yaml'), scenario]
    if argument('max_speed'):
        parameters.append({'max_speed': float(argument('max_speed'))})
    if argument('dynamic_position'):
        parameters.append({'dynamic_enabled': True, 'dynamic_position': [
            float(value) for value in argument('dynamic_position').split(',')]})

    slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node',
                name='slam_toolbox', output='log',
                parameters=[os.path.join(config, 'slam.yaml')])
    nodes = [Node(package=PACKAGE, executable=name, name=name, output='screen',
                  parameters=parameters) for name in NODES]
    logger = Node(package=PACKAGE, executable='mission_logger', name='mission_logger',
                  output='screen', parameters=parameters + [
                      {'output_dir': argument('output_dir'), 'label': argument('label')}])
    actions = [slam, *nodes, logger, RegisterEventHandler(OnProcessExit(
        target_action=logger, on_exit=[Shutdown(reason='місію завершено')]))]
    if argument('rviz') == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='log',
                            arguments=['-d', os.path.join(config, 'mission.rviz')],
                            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    defaults = {'scenario': 'base', 'max_speed': '', 'dynamic_position': '',
                'label': 'mission', 'output_dir': 'results/last', 'rviz': 'false'}
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=value)
         for name, value in defaults.items()]
        + [OpaqueFunction(function=create_nodes)])
