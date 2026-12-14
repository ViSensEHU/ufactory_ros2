from setuptools import find_packages, setup

package_name = 'spacemouse_teleop'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # ('share/' + package_name + '/launch', ['launch/green_follower.launch.py']),
        # ('share/' + package_name + '/launch', ['launch/grasping.launch.py']),
        # ('share/' + package_name + '/launch', ['launch/schuko_grasping.launch.py']),
        # ('share/' + package_name + '/model', ['model/yolo11n.pt']),
        # ('share/' + package_name + '/model', ['model/yolo26-seg_finetuning.pt']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='javier.arambarri@ehu.eus',
    description='spacemouse_teleop package',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'spacemouse_teleop_node = spacemouse_teleop.3dconnexion_spacemouse_node:main',
        ],
    },
)
