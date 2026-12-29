import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'warehouse_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='Control nodes of the warehouse robot',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'go_to_point_server = warehouse_control.go_to_point_server:main',
            'battery_simulator = warehouse_control.battery_simulator:main',
            'order_manager = warehouse_control.order_manager:main',
            'order_client = warehouse_control.order_client:main',
            'rviz_markers = warehouse_control.rviz_markers:main',
        ],
    },
)
