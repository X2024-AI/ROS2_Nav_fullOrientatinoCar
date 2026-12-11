from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'omnicar_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='omnicar maintainers',
    maintainer_email='omnicar@example.com',
    keywords=['ROS'],
    classifiers=[
        'Intended Audience :: Developers',
        'License :: OSI Approved :: Apache Software License',
        'Programming Language :: Python :: 3',
        'Topic :: Software Development',
    ],
    description='Base driver of the 4-omni-wheel car (USB CDC link, kinematics, odometry).',
    long_description_content_type='text/markdown',
    entry_points={
        'console_scripts': [
            'serial_bridge = omnicar_base.serial_bridge:main',
            'base_controller = omnicar_base.base_controller:main',
            'fake_mcu = omnicar_base.fake_mcu:main',
            'odom_check = omnicar_base.odom_check:main',
        ],
    },
)
