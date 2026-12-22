"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: Python package setup (ament_python): installs the package, the launch
         and config files and the executables `player` and `sim2d`.
"""
from glob import glob

from setuptools import setup

package_name = 'robocup_team'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.testing'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tim Bendele',
    maintainer_email='student@boun.edu.tr',
    description='Three-robot soccer team for robocup_sim (EE 451 term project)',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'player = robocup_team.player_node:main',
            'sim2d = robocup_team.testing.sim2d:main',
        ],
    },
)
