from setuptools import setup

setup(name='lidar_tuning', version='0.1.0', packages=['lidar_tuning'],
      package_data={'lidar_tuning': ['web/*.html', 'web/*.css', 'web/*.js']},
      data_files=[('share/ament_index/resource_index/packages', ['resource/lidar_tuning']),
                  ('share/lidar_tuning', ['package.xml'])],
      install_requires=['setuptools'], zip_safe=False,
      maintainer='2026 AEL Team1', maintainer_email='team1@example.com',
      description='Local browser console for allowlisted LiDAR parameters', license='TODO',
      entry_points={'console_scripts': ['lidar_tuning_ui = lidar_tuning.server:main']})
