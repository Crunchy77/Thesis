from setuptools import setup

package_name = 'my_pursuit'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/sim_pure_pursuit_launch.py']),
        ('share/' + package_name + '/config', ['config/pure_pursuit_params.yaml']),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Pure Pursuit controller and waypoint visualizer (Python, ROS2 Foxy)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'pure_pursuit_node = my_pursuit.pure_pursuit_node:main',
            'waypoint_visualizer_node = my_pursuit.waypoint_visualizer_node:main',
        ],
    },
)