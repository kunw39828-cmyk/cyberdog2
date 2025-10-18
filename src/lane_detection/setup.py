from setuptools import setup
import os
from glob import glob

package_name = 'lane_detection'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        (os.path.join('share', package_name, 'models'), glob('models/*')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        ('share/' + package_name, ['package.xml']),
         (os.path.join('share', package_name, 'launch'),
         glob(os.path.join('launch', '*')))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dog_control = lane_detection.dog_control:main',
            'fsm = lane_detection.fsm:main',
            'dogmotion = lane_detection.dogmotion:main',
            'dognavigation = lane_detection.dognavigation:main',
            'stage1 = lane_detection.stage1:main',
            'stage2 = lane_detection.stage2:main',
            'stage3 = lane_detection.stage3:main', 
            'stage5 = lane_detection.stage5:main',
            'stage6 = lane_detection.stage6:main', 
            'stage7 = lane_detection.stage7:main', 
            'stage8 = lane_detection.stage8:main',             
            'qr_scan = lane_detection.qr_scan:main',
            'odom = lane_detection.tftodom:main',
            'key = lane_detection.keybroad:main',
            'map = lane_detection.mapprocessor:main',
            'masktomap = lane_detection.masktomap:main',
            'mapyellow = lane_detection.mapyellow:main',
            'saver = lane_detection.octmapsaver:main',
            'points = lane_detection.yellowcostmap:main',
            'send_goal = lane_detection.send_goal:main',
            'set_initial_pose = lane_detection.set_initial_pose:main',
            'planner = lane_detection.planner:main',
            'green = lane_detection.detect_green:main',
            'arrow_service = lane_detection.green_arrow_detector_server:main',
            'arrow_client = lane_detection.green_arrow_detector_client:main',
            'mainstream = lane_detection.mainstream:main',
            'tasks = lane_detection.tasks:main'
        ],
    },
)
