from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'robot_sim'


def data(folder, pattern='*'):
    """Installe les fichiers de <folder> dans share/robot_sim/<folder>."""
    return (os.path.join('share', package_name, folder),
            glob(os.path.join(folder, pattern)))


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        data('launch', '*.launch.py'),
        data('urdf'),
        data('worlds'),
        data('config'),
        data('rviz'),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aafissou',
    maintainer_email='afissou.assouma@epitech.eu',
    description='Robot mobile différentiel simulé : lidar, évitement, suivi de point.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lidar_monitor = robot_sim.lidar_monitor:main',
            'obstacle_avoider = robot_sim.obstacle_avoider:main',
            'goal_follower = robot_sim.goal_follower:main',
            'trajectory_recorder = robot_sim.trajectory_recorder:main',
        ],
    },
)
