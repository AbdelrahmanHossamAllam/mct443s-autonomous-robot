from glob import glob

from setuptools import setup

package_name = 'robot_visualization'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MCT443s team',
    maintainer_email='team@example.com',
    description='RViz view of what the robot knows',
    license='MIT',
    entry_points={'console_scripts': [
        'environment_markers_node = robot_visualization.environment_markers_node:main',
    ]},
)
