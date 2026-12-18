from glob import glob

from setuptools import find_packages, setup

PACKAGE = 'drone_mission'
EXECUTABLES = {
    'planner': 'planner_node',
    'mission_manager': 'mission_manager',
    'path_follower': 'path_follower',
    'safety_monitor': 'safety_monitor',
    'obstacle_spawner': 'obstacle_spawner',
    'mission_logger': 'mission_logger',
}

setup(
    name=PACKAGE,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{PACKAGE}']),
        (f'share/{PACKAGE}', ['package.xml']),
        (f'share/{PACKAGE}/launch', glob('launch/*.py')),
        (f'share/{PACKAGE}/config', glob('config/*.*')),
        (f'share/{PACKAGE}/config/scenarios', glob('config/scenarios/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='Автономна місія дрона',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        f'{name} = {PACKAGE}.nodes.{module}:main'
        for name, module in EXECUTABLES.items()]},
)
