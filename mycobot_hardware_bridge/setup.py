from glob import glob
from setuptools import find_packages, setup


package_name = 'mycobot_hardware_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='ts',
    maintainer_email='saeedharb00@gmail.com',
    description='MoveIt 2 trajectory bridge for a MyCobot 280 socket server.',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'trajectory_bridge = mycobot_hardware_bridge.bridge:main',
        ],
    },
)
