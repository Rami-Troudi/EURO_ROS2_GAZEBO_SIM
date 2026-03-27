from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'vision_color_mapper'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='adem',
    maintainer_email='dalyademoff@gmail.com',
    description='Vision color combination detector for BT action updates',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'color_combo_detector = vision_color_mapper.color_combo_detector:main',
        ],
    },
)
