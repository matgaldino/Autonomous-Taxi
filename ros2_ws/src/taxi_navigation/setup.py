from setuptools import find_packages, setup
from glob import glob

package_name = 'taxi_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Matheus',
    maintainer_email='matheusgaldino2011@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ride_manager = taxi_navigation.ride_manager:main',
            'path_publisher = taxi_navigation.path_publisher:main',
            'path_follower = taxi_navigation.path_follower:main',
            'control_mux = taxi_navigation.control_mux:main',
            'filtered_path = taxi_navigation.filtered_path:main',
        ],
    },
)
