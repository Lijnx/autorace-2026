from setuptools import setup

package_name = 'lidar_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Tony',
    maintainer_email='tony@example.com',
    description='LiDAR perception and camera-LiDAR fused mapping',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'lidar_visualizer = lidar_perception.visualizer:main',
            'perception_dashboard = lidar_perception.dashboard:main',
            'fused_map = lidar_perception.fused_map:main',
            'trajectory_planner = lidar_perception.trajectory_planner:main',
        ],
    },
)
