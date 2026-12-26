from setuptools import find_packages, setup

package_name = 'mission_handlers'

setup(
    name=package_name,
    version='0.1.0',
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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AutoRace team',
    maintainer_email='team@example.org',
    description='Independent mission station handlers for AutoRace 2026',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'traffic_light_handler = mission_handlers.traffic_light.traffic_light_handler:main',
            'parking_handler = mission_handlers.parking.parking_handler:main',
            'barrier_handler = mission_handlers.barrier.barrier_handler:main',
            'finish_handler = mission_handlers.finish.finish_handler:main',
            'stop_line_handler = mission_handlers.stop_line.stop_line_handler:main',
            'mission_manager = mission_handlers.mission.mission_manager:main',
        ],
    },
)
