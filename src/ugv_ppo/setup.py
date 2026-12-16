import os
from glob import glob
from setuptools import setup

package_name = 'ugv_ppo'

setup(
    name=package_name,
    version='0.0.0',
    packages=['scripts'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'models'), glob('models/*.zip')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'world'), glob('world/*')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sachin',
    maintainer_email='sachin@todo.todo',
    description='UGV Mecanum PPO + A* navigation package',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'test_ppo = scripts.test_ppo:main',
            'train_ppo = scripts.train_ppo:main',
            'odom_tf_broadcaster = scripts.odom_tf_broadcaster:main',
        ],
    },
)
