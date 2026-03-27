from setuptools import find_packages, setup

package_name = 'mecanisme'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='adem',
    maintainer_email='dalyademoff@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'servo_sender_interactive = mecanisme.servo_sender_interactive:main',
            'test_servo_publisher = mecanisme.test_servo_publisher:main',
            'mechanism_action_controller = mecanisme.mechanism_action_controller:main',
            'mechanism_sender_interactive = mecanisme.mechanism_sender_interactive:main',
        ],
    },
)
