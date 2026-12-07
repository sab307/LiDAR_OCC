import os
from glob import glob

from setuptools import setup

package_name = 'pcstream_sender'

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
    maintainer='Sab',
    maintainer_email='sab@example.com',
    description='Robot-side sender of the RR100 live point cloud link.',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sender_node = pcstream_sender.sender_node:main',
            'fake_ouster = pcstream_sender.fake_ouster_node:main',
        ],
    },
)
