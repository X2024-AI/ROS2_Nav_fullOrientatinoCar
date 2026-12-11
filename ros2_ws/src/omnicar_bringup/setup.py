from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'omnicar_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config', 'bt'), glob('config/bt/*.xml')),
        (os.path.join('share', package_name, 'config', 'livox'), glob('config/livox/*.json')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
    ],
    install_requires=['setuptools', 'pyyaml'],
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
    description='Launch files, Nav2/SLAM parameters and tools for the 4-omni-wheel car.',
    long_description_content_type='text/markdown',
    entry_points={
        'console_scripts': [
            'seed_amcl = omnicar_bringup.seed_amcl:main',
            'particle_relay = omnicar_bringup.particle_relay:main',
            'goto = omnicar_bringup.goto:main',
            'patrol = omnicar_bringup.patrol:main',
            'save_map = omnicar_bringup.save_map:main',
        ],
    },
)
