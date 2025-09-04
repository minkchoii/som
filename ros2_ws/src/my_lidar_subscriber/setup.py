from setuptools import find_packages, setup

package_name = 'my_lidar_subscriber'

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
    maintainer='som',
    maintainer_email='som@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lidar_reader = my_lidar_subscriber.lidar_reader:main',
             'my_lidar_subscriber = my_lidar_subscriber.lidar_reader:main',
              'avoid_drive = my_lidar_subscriber.avoid_drive:main',
              'lidar_trigger_drive = my_lidar_subscriber.lidar_trigger_drive:main',
        ],
    },
)
