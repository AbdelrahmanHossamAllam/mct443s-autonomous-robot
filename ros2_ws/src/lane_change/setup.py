from setuptools import setup

package_name = 'lane_change'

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
    description='Decides when to change lane',
    license='MIT',
    entry_points={'console_scripts': [
        'lane_change_decision_node = lane_change.lane_change_decision_node:main',
    ]},
)
