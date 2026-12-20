from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'mobile_robot_navigation'

setup(
    name=package_name,
    version='0.1.0',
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
            glob('launch/*.py')
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')
        ),
        (
            os.path.join('share', package_name, 'rviz'),
            glob('rviz/*.rviz')
        ),
        (
            os.path.join('share', package_name, 'maps'),
            glob('maps/*.yaml') + glob('maps/*.pgm')
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jules',
    maintainer_email='jules@todo.todo',
    description='Navigation autonome du robot mobile sous ROS 2',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [],
    },
)
