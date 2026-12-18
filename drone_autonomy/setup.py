import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'drone_autonomy'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='illia',
    maintainer_email='illia@todo.todo',
    description='Autonomous UAV control with Weighted A* (Variant 39)',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mission_node = drone_autonomy.mission_node:main',
        ],
    },
)
