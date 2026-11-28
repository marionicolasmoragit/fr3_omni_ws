from glob import glob

from setuptools import setup

package_name = 'omni_teleop_v2'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TODO',
    maintainer_email='todo@example.com',
    description='Teleoperación Omni -> FR3 con realimentación háptica',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'omni_teleop_node = omni_teleop_v2.teleop_node:main',
            'fake_omni = omni_teleop_v2.fake_omni:main',
            'fake_robot_side = omni_teleop_v2.fake_robot_side:main',
        ],
    },
)
