from setuptools import setup

package_name = 'simulation_tests'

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
    description='Automatic tests and scoring',
    license='MIT',
    entry_points={'console_scripts': [
        'score_task_run = simulation_tests.score_task_run:main',
        'test_robot_driving = simulation_tests.test_robot_driving:main',
        'test_track_worlds = simulation_tests.test_track_worlds:main',
        'test_sensors = simulation_tests.test_sensors:main',
        'test_lane_detection = simulation_tests.test_lane_detection:main',
    ]},
)
