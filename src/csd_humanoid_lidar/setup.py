from setuptools import find_packages, setup

package_name = 'csd_humanoid_lidar'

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
    maintainer='mongkul',
    maintainer_email='mongkul@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },

    entry_points={
        'console_scripts': [
            'lidar_obstacle_node = csd_humanoid_lidar.lidar_obstacle_node:main',
            'lidar_clustering_node = csd_humanoid_lidar.lidar_clustering_node:main',
            'lidar_pointcloud_node = csd_humanoid_lidar.lidar_pointcloud_node:main',
        ],
    },
)
