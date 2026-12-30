from glob import glob

from setuptools import find_packages, setup

package_name = 'explore_and_find'
share = 'share/' + package_name

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (share, ['package.xml']),
        (share + '/launch', glob('launch/*.launch.py')),
        (share + '/config', glob('config/*.yaml')),
        (share + '/worlds', glob('worlds/*')),
        (share + '/rviz', glob('rviz/*.rviz')),
        (share + '/weights', glob('weights/*')),
        (share + '/models/waffle_pi_explorer', glob('models/waffle_pi_explorer/*')),
        (share + '/models/fire_hydrant', glob('models/fire_hydrant/model.*')),
        (share + '/models/fire_hydrant/meshes', glob('models/fire_hydrant/meshes/*')),
        (share + '/models/fire_hydrant/materials/textures',
         glob('models/fire_hydrant/materials/textures/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Parsa Yadollahi',
    maintainer_email='parsafarsani007@gmail.com',
    description='TurtleBot3 that explores unknown rooms, finds an object and marks it on the map',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'detector_node = explore_and_find.detector_node:main',
            'mission_node = explore_and_find.mission_node:main',
        ],
    },
)
