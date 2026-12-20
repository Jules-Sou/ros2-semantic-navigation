from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'mobile_robot_gazebo'


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml'],
        ),
        (
            os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.world'),
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jules',
    maintainer_email='jules@example.com',
    description='Environnements et scénarios Gazebo du robot mobile.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'dynamic_obstacles_node = mobile_robot_gazebo.dynamic_obstacles_node:main',
            'scenario_manager_node = mobile_robot_gazebo.scenario_manager_node:main',
        ],
    },
)