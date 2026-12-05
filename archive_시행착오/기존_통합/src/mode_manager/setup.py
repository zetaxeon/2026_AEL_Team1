import os
from glob import glob
from setuptools import setup

package_name = 'mode_manager'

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
    description='구간 전환 (VISION/LIDAR) 및 /drive 출력',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mode_manager_node = mode_manager.mode_manager_node:main',
        ],
    },
)
