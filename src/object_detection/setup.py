from setuptools import setup
from glob import glob
import os

package_name = 'object_detection'

package_dir = os.path.dirname(os.path.abspath(__file__))
os.chdir(package_dir)

setup(
    name=package_name,
    version='0.1.0',

    packages=[
        package_name,
        package_name + '.backends',
        package_name + '.vision',
    ],

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml'],
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
    ],

    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,

    maintainer='AutoRace team',
    maintainer_email='team@example.org',

    description='YOLOv8 object detection ROS 2 package',
    license='Apache-2.0',

    entry_points={
        'console_scripts': [
            'detector_node = object_detection.detector_node:main',
        ],
    },
)
