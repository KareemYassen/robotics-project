from setuptools import find_packages, setup

package_name = 'autonomous_robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/track_drive.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pi',
    maintainer_email='pi@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'image_processing_node = autonomous_robot.image_processing_node:main',
            'robot_controller_node = autonomous_robot.robot_controller_node:main',
            'camera_node = autonomous_robot.camera_node:main',
        ],
    },
)
