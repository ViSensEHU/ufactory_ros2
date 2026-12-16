from setuptools import find_packages, setup

package_name = 'vision_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/green_follower.launch.py']),
        ('share/' + package_name + '/launch', ['launch/grasping.launch.py']),
        ('share/' + package_name + '/launch', ['launch/schuko_grasping.launch.py']),
        ('share/' + package_name + '/model', ['model/yolo11n.pt']),
        ('share/' + package_name + '/model', ['model/yolo26-seg_finetuning.pt']),
        ('share/' + package_name + '/model', ['model/best.pt']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='javier.arambarri@ehu.eus',
    description='vision_control package',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'green_filter_node = vision_control.green_filter_node:main',
            'yolo_detection_node = vision_control.yolo_detection_node:main',
            'schuko_detection_node = vision_control.schuko_detection_node:main',
            'center_vs_node = vision_control.center_visual_servoing_node:main',
            'center_vs_schuko_node = vision_control.center_visual_servoing_schuko_node:main',
            'xarm_visual_servo_controller = vision_control.xarm_visual_servo_controller:main',
            'xarm_visual_servo_controller_lifecycle = vision_control.xarm_visual_servo_controller_lifecycle:main',
            'tracking_node = vision_control.tracking_node:main',
            'tracking_schuko_node = vision_control.tracking_schuko_node:main',
            'grasping_node = vision_control.grasping_node:main',
            'grasping_schuko_node = vision_control.grasping_schuko_node:main',
            'main_fsm_node = vision_control.main_fsm:main',
            'main_schuko_fsm_node = vision_control.main_schuko_fsm:main',
            'depth_test_node = vision_control.depth_test_node:main',
            'med_latencia_depth = vision_control.med_latencia_depth:main'
        ],
    },
)
