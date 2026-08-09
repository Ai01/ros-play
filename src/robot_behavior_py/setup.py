from setuptools import find_packages, setup

package_name = 'robot_behavior_py'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dev',
    maintainer_email='dev@example.com',
    description='Python 反应式避障节点',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'obstacle_avoidance_node = robot_behavior_py.obstacle_avoidance_node:main',
            'virtual_laser_node = robot_behavior_py.virtual_laser_node:main',
            'moving_obstacle_node = robot_behavior_py.moving_obstacle_node:main',
        ],
    },
)
