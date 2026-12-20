from setuptools import find_packages, setup

package_name = 'mobile_robot_semantic'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jules',
    maintainer_email='jules@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'semantic_velocity_node = mobile_robot_semantic.semantic_velocity_node:main',
            'behavior_manager_node = mobile_robot_semantic.behavior_manager_node:main',
            'obstacle_tracking_node = mobile_robot_semantic.obstacle_tracking_node:main',
            'semantic_fusion_node = mobile_robot_semantic.semantic_fusion_node:main',
            'yolo_detector_node = mobile_robot_semantic.yolo_detector_node:main',
        ],
    },
)
