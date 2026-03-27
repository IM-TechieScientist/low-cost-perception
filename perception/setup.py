from setuptools import find_packages, setup

package_name = 'perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=[
        'setuptools',
        'rclpy',
        'sensor_msgs',
        'nav_msgs',
        'geometry_msgs',
        'cv_bridge',
    ],
    zip_safe=True,
    maintainer='raj',
    maintainer_email='raj@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'map_node = perception.map:main',
            'optical_flow = perception.vis_odo:main',
            'hacky_fix = perception.hacky_fix:main',
            'safety= perception.safety:main',
        ],
    },
)
