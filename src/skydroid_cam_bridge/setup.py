import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'skydroid_cam_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(include=[package_name, package_name + '.*']),
    package_data={package_name: ['static/*']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config', 'profiles'), glob('config/profiles/*.yaml')),
        (os.path.join('share', package_name, 'config', 'defaults'), glob('config/defaults/*.yaml')),
        (os.path.join('share', package_name, 'config', 'camera_definitions'), glob('config/camera_definitions/*.xml')),
        (os.path.join('share', package_name, 'config', 'calibrations'),
         [f for f in glob('config/calibrations/*') if os.path.isfile(f)]),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Calvin Rubens',
    maintainer_email='calvin.rubens@indrorobotics.com',
    author='Calvin Rubens',
    author_email='calvin.rubens@indrorobotics.com',
    description='ROS 2 and MAVLink bridge to Skydroid TOP protocol gimbal cameras.',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'skydroid_cam_bridge = skydroid_cam_bridge.entry:main',
            'headless = skydroid_cam_bridge.headless:main',
            'camera_definition = skydroid_cam_bridge.tools.camera_definition:main',
            'skydroid_webui = skydroid_cam_bridge.webui:main',
            'skydroidctl = skydroid_cam_bridge.skydroidctl:main',
            'skydroid_core = skydroid_cam_bridge.core:main',
        ],
    },
)
