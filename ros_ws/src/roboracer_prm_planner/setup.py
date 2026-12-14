import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'roboracer_prm_planner'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='monisha',
    maintainer_email='monisha@mail.com',
    description='Probabilistic roadmap (PRM) path planner on the occupancy grid from /map.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'prm_planner_node = roboracer_prm_planner.prm_planner_node:main',
        ],
    },
)
