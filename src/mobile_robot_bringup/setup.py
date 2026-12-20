from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'mobile_robot_bringup'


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
    description='Lancement et orchestration du système robotique ROS 2.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': ['cmd_vel_safety = mobile_robot_bringup.cmd_vel_safety:main'],
    },
)