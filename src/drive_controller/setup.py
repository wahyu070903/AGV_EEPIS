import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'drive_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='orsted-793',
    maintainer_email='wahyudwiahmadi793@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'kinematics_node = drive_controller.kinematics_node:main',
            'ddmr_kinec_node = drive_controller.kinematics_ddmr:main',
            'agv_kinec_node = drive_controller.kinematics_agv:main',
        ],
    },
)
