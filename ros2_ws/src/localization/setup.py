from glob import glob

from setuptools import setup

package_name = 'localization'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MCT443s team',
    maintainer_email='team@example.com',
    description='EKF joining wheel odometry and IMU',
    license='MIT',
    entry_points={'console_scripts': [
    ]},
)
