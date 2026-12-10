from setuptools import find_packages, setup

package_name = 'taxi_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/road_network.yaml', 'config/road_network_test.yaml']),
        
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
            'path_publisher = taxi_navigation.path_publisher:main',
            'path_follower = taxi_navigation.path_follower:main',
            'control_mux = taxi_navigation.control_mux:main',
        ],
    },
)
