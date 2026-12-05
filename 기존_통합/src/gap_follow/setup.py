from setuptools import setup

package_name = 'gap_follow'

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
    description='구간2: LiDAR Follow the Gap -> /drive (launch에서 /drive_lidar)',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gap_follow_node = gap_follow.gap_follow_node:main',
        ],
    },
)
