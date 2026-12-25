from setuptools import setup

package_name = 'robot_driver'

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
    description='Motor commands, wheel odometry, ESP32 link and webcam',
    license='MIT',
    entry_points={'console_scripts': [
        'esp32_link_node = robot_driver.esp32_link_node:main',
        'motor_driver_node = robot_driver.motor_driver_node:main',
        'webcam_node = robot_driver.webcam_node:main',
        'wheel_odometry_node = robot_driver.wheel_odometry_node:main',
    ]},
)
