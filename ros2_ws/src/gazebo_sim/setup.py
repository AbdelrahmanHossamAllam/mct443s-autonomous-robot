from glob import glob

from setuptools import setup

package_name = 'gazebo_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MCT443s team',
    maintainer_email='team@example.com',
    description='Gazebo worlds and simulated hardware',
    license='MIT',
    entry_points={'console_scripts': [
        'camera_noise_node = gazebo_sim.camera_noise_node:main',
        'ultrasonic_sim_node = gazebo_sim.ultrasonic_sim_node:main',
        'encoder_sim_node = gazebo_sim.encoder_sim_node:main',
        'world_generator = gazebo_sim.world_generator:main',
    ]},
)
