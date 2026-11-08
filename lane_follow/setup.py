import os
from glob import glob
from setuptools import setup

package_name = 'lane_follow'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='2026 AEL Team1',
    maintainer_email='team1@example.com',
    description='구간1: 카메라 노란 차선 추종 -> /drive_vision',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lane_follow_node = lane_follow.lane_follow_node:main',
        ],
    },
)
