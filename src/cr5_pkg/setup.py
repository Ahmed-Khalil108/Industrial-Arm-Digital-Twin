from setuptools import find_packages, setup

package_name = 'cr5_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gatein',
    maintainer_email='gatein@todo.todo',
    description='ROS 2 hardware interface, MoveIt 2 MQTT bridge, and hybrid digital twin trajectory server for Dobot CR5',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'cr5_hardware_node=cr5_pkg.cr5_hardware_node:main',
            'cr5_interface_node=cr5_pkg.cr5_interface_node:main',
            'cr5_trajectory_server=cr5_pkg.cr5_trajectory_server:main'
        ],
    },
)
