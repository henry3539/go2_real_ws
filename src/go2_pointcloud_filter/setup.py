from glob import glob
from setuptools import setup

package_name = 'go2_pointcloud_filter'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Henry',
    maintainer_email='henry@example.com',
    description='Standalone filtering pipeline for FAST-LIO2 registered point clouds.',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'pointcloud_filter = go2_pointcloud_filter.pointcloud_filter:main',
        ],
    },
)
