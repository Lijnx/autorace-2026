from glob import glob

from setuptools import setup

name = 'lane_vision'

setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='AutoRace team',
    maintainer_email='team@example.org',
    description='Shared lane detection and camera geometry',
    license='Apache-2.0',
)
