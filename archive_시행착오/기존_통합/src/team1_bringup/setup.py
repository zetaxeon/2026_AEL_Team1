import os
from glob import glob
from setuptools import setup

package_name = 'team1_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='2026 AEL Team1',
    maintainer_email='team1@example.com',
    description='팀1 전체 실행 launch 및 파라미터',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'deadman_gate = team1_bringup.deadman_gate:main',
        ],
    },
)
