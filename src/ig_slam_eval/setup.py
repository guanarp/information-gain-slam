from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'ig_slam_eval'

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
    maintainer='Jose Rios',
    maintainer_email='jcr2237@columbia.edu',
    description='Minimal experiment data logging for Information Gain SLAM.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'eval_logger_node = ig_slam_eval.eval_logger_node:main',
        ],
    },
)
