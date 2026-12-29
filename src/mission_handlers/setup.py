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
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'parking_handler = mission_handlers.parking.parking_handler:main',
        ],
    },
)
