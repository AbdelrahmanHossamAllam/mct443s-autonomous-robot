from glob import glob

from setuptools import setup

package_name = 'robot_description'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MCT443s team',
    maintainer_email='team@example.com',
    description='Robot model and the one config file with all values',
    license='MIT',
    entry_points={'console_scripts': [
        'sensor_layout_drawing = robot_description.sensor_layout_drawing:main',
    ]},
)
