from glob import glob
from setuptools import setup

name = 'hazardscout_sim'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.launch.py')),
        ('share/' + name + '/config', glob('config/*.yaml')),
        ('share/' + name + '/worlds', glob('worlds/*.sdf')),
    ],
    entry_points={'console_scripts': [
        'robot_sim = hazardscout_sim.ros_node:main',
    ]},
)
