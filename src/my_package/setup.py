from setuptools import setup, find_packages
from glob import glob
import os

package_name = 'my_package'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test', 'test.*']),

    # ★ launch / resource / package.xml を確実に install
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],

    install_requires=[
        'setuptools',
        'dynamixel-sdk>=3.7.0',
    ],
    include_package_data=True,
    zip_safe=False,
    python_requires='>=3.8',

    maintainer='yasutaka',
    maintainer_email='yasutaka@todo.todo',
    description='fetch-and-carry mobile manipulator package',
    license='TODO: License declaration',

    entry_points={
        'console_scripts': [
            'pub_test = my_package.pub_test:main',
            'oakd_pub = my_package.oakd_pub:main',
            'oakd_sub = my_package.oakd_sub:main',
            'oakd_sub_yolo = my_package.oakd_sub_yolo:main',
            'oakd_sub_yolo_depth_yfront = my_package.oakd_sub_yolo_depth_yfront:main',

            'new_wheel_control = my_package.new_wheel_control:main',
            'command_manual = my_package.command_manual:main',

            'dxl_one = my_package.dxl_one:main',
            'braccio_ik_solver = my_package.braccio_ik_solver:main',

            'world_model = my_package.world_model_node:main',

            'SMACH_demo = my_package.SMACH_demo:main',
            'SMACH_subclass_demo = my_package.SMACH_subclass_demo:main',
            'smach_fetch_and_carry = my_package.smach_fetch_and_carry:main',
            'reachable_xy_click_to_arm = my_package.reachable_xy_click_to_arm:main',
            'carry_planner = my_package.carry_planner:main',
        ],
    },
)
