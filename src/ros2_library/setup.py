from setuptools import setup, find_packages
from glob import glob
import os

package_name = 'ros2_library'

setup(
    name=package_name,
    version='0.0.1',  # Aggiorna la versione se necessario
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'srv'), glob('srv/*.srv')),  # Include i file .srv
    ],
    install_requires=['setuptools', 'pymavlink'], 
    zip_safe=True,
    maintainer='andrea',
    maintainer_email='andreanora03@gmail.com',
    description='Libreria di gestione droni per ROS2 basata su Ardupilot SITL',
    license='Apache-2.0',
    #tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'library_node = ros2_library.library:main',
            'library_node2 = ros2_library.library2:main',
            'collision_avoidance = ros2_library.collision_avoidance:main',
	        'test_node_library = ros2_library.test_node_library:main',
            'test_node_collision = ros2_library.test_node_collision:main'
        ],
    },
)
