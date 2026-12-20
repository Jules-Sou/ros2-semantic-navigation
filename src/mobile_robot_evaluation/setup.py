import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mobile_robot_evaluation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')
        ),
    ],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jules',
    maintainer_email='jules@todo.todo',

    description='Evaluation experimentale de la navigation autonome.',
    license='Apache-2.0',

    entry_points={
        'console_scripts': [
            'data_logger_node = mobile_robot_evaluation.data_logger_node:main',
            'metrics_node = mobile_robot_evaluation.metrics_node:main',
            'mission_manager_node = mobile_robot_evaluation.mission_manager_node:main',
        ],
    },
)
