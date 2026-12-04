from glob import glob

from setuptools import find_packages, setup

package_name = 'patrol_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bit',
    maintainer_email='2357359216@qq.com',
    description='Offline continuous trajectory tracking for three TurtleBot3 robots.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'offline_waypoint_server = patrol_pkg.offline_waypoint_server:main',
            'offline_trajectory_builder = patrol_pkg.offline_trajectory_builder:main',
            'decoupling_waypoint_follower = patrol_pkg.decoupling_waypoint_follower:main',
        ],
    },
)
