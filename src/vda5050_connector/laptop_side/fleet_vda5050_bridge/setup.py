from glob import glob

from setuptools import find_packages, setup

package_name = 'fleet_vda5050_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='spidey',
    maintainer_email='01fe23bar004@kletech.ac.in',
    description='Open-RMF <-> VDA 5050 (MQTT) bridge, laptop side',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'talker = fleet_vda5050_bridge.talker_node:main',
            'listener = fleet_vda5050_bridge.listener_node:main',
            'mock_agv = fleet_vda5050_bridge.tools.mock_agv:main',
            'mock_rmf = fleet_vda5050_bridge.tools.mock_rmf:main',
            'mqtt_monitor = fleet_vda5050_bridge.tools.mqtt_monitor:main',
            'e2e_talker = fleet_vda5050_bridge.tools.e2e_talker:main',
            'e2e_listener = fleet_vda5050_bridge.tools.e2e_listener:main',
            'e2e_rmf = fleet_vda5050_bridge.tools.e2e_rmf:main',
            'e2e_robot = fleet_vda5050_bridge.tools.e2e_robot:main',
            'link_probe = fleet_vda5050_bridge.tools.link_probe:main',
            'cross_check = fleet_vda5050_bridge.tools.cross_check:main',
        ],
    },
)
