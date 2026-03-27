from setuptools import find_packages, setup

package_name = 'simulation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/eurobot_graphical.launch.py',
            'launch/sim_adapters.launch.py',
            'launch/software_only.launch.py',
        ]),
        ('share/' + package_name + '/rviz', ['rviz/eurobot_sim.rviz']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='adem',
    maintainer_email='dalyademoff@gmail.com',
    description='Eurobot 2026 simulation adapters and graphical bringup',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fake_enemy_nearby = simulation.fake_enemy_nearby:main',
            'fake_jack_signal = simulation.fake_jack_signal:main',
            'fake_mechanism_status = simulation.fake_mechanism_status:main',
            'fake_navigator_bridge = simulation.fake_navigator_bridge:main',
            'fake_vision_combo = simulation.fake_vision_combo:main',
        ],
    },
)
