import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'uav_ppo'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        # Include trained models if needed
        (os.path.join('share', package_name, 'models'), glob('models/*.zip')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aarush',
    maintainer_email='aarush@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
           'ppo_inference = uav_ppo.ppo_inference_node:main',
           'setpoints_node = uav_ppo.setpoints_node:main',
           'gazebo_uav_pose = uav_ppo.gazebo_uav_pose:main',
           'obstacle_detector_publisher = uav_ppo.obstacle_detector_publisher:main',
           'apriltag_detector = uav_ppo.apriltag_detector_node:main',
        ],
    },
)
