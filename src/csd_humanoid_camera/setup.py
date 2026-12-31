
from setuptools import find_packages, setup

package_name = 'csd_humanoid_camera'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mongkul',
    maintainer_email='mongkul@todo.todo',
    description='KH-HUMANOID ROS 2 Camera Node',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'camera_node = csd_humanoid_camera.camera_node:main',
            'camera_calibration_node = csd_humanoid_camera.camera_calibration_node:main',
        ],
    },
)

