from setuptools import find_packages, setup

package_name = 'cc_motion'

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
    description='MoveBall action server (baseline pick-and-place, MPC hand-off) and manual CLI',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'move_ball = cc_motion.node:main',
            'cc = cc_motion.cli:main',
        ],
    },
)
