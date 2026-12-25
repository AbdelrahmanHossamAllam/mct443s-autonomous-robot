from setuptools import setup

package_name = 'motion_controller'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MCT443s team',
    maintainer_email='team@example.com',
    description='Pure Pursuit steering and speed control',
    license='MIT',
    entry_points={'console_scripts': [
        'motion_controller_node = motion_controller.motion_controller_node:main',
    ]},
)
