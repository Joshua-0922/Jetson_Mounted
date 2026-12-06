from glob import glob

from setuptools import find_packages, setup

package_name = 'flight_recorder'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Joshua-0922',
    maintainer_email='nayoonho0922@snu.ac.kr',
    description='Record camera frames and PX4 state to disk on command',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'recorder_node = flight_recorder.recorder_node:main',
            'recorder_ctl = flight_recorder.ctl:main',
        ],
    },
)
