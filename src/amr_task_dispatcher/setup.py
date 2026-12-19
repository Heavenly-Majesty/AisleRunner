from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'amr_task_dispatcher'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='amr_dev',
    maintainer_email='dev@example.com',
    description='ROS 2 Action dispatcher for A-to-B delivery task sequences and lap timing.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'task_dispatcher_node = amr_task_dispatcher.task_dispatcher_node:main',
        ],
    },
)
