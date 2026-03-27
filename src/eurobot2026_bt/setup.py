import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'eurobot2026_bt'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(include=[package_name, f"{package_name}.*"]),
    data_files=[
        # Package index
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        # Package metadata
        ('share/' + package_name, ['package.xml']),
        # Launch files
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        # Documentation
        (os.path.join('share', package_name), ['README.md']),
    ],
    install_requires=[
        'setuptools',
        'opencv-python',
        'numpy',
        'py_trees',
    ],
    zip_safe=True,
    maintainer='adem',
    maintainer_email='dalyademoff@gmail.com',
    description='Behavior Tree based state machine with ArUco marker detection for Eurobot 2026',
    long_description=open('README.md').read(),
    long_description_content_type='text/markdown',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Behavior tree nodes
            'bt_yellow = eurobot2026_bt.bt_yellow:main',
            'bt_blue = eurobot2026_bt.bt_blue:main',
            # Static navigation behavior tree (static phase + dynamic transition)
            'static_navigation_bt = eurobot2026_bt.static_navigation_bt:main',
            # Add other nodes here when needed
            'static_smach = eurobot2026_bt.static_smach:main',
                            ],
    },
)
