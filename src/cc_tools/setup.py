from setuptools import find_packages, setup

package_name = 'cc_tools'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ME206A team',
    maintainer_email='todo@todo.todo',
    description='Bring-up, calibration and data-recording tools (Phase 2)',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_tf = cc_tools.camera_tf:main',
            'check_system = cc_tools.check_system:main',
            'velocity_test = cc_tools.velocity_test:main',
            'identify_tags = cc_tools.identify_tags:main',
            'handeye_calibrate = cc_tools.handeye:main',
            'capture_pose = cc_tools.poses:capture_main',
            'go_to_pose = cc_tools.poses:go_main',
            'touch_board = cc_tools.touch_board:main',
            'record_bag = cc_tools.record_bag:main',
            'extract_frames = cc_tools.extract_frames:main',
            'layouts = cc_tools.layouts:main',
            'gripper = cc_tools.gripper:main',
            'check_placement = cc_tools.check_placement:main',
            'placement_view = cc_tools.placement_view:main',
        ],
    },
)
