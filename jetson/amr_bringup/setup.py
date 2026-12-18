import os
from glob import glob
from setuptools import setup

package_name = 'amr_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='taeyoung',
    maintainer_email='taeyoung@todo.todo',
    description='Yahboom 4WD AMR bringup',
    license='MIT',
    entry_points={
        'console_scripts': [
            'cmd_vel_bridge = amr_bringup.cmd_vel_bridge:main',
            'imu_publisher = amr_bringup.imu_publisher:main',
            'wheelbase_calib = amr_bringup.wheelbase_calib:main',
        ],
    },
)
