from setuptools import find_packages, setup

package_name = 'cc_perception'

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
    description='Board-state perception: per-hole empty / colour from RGB-D (Phase 6)',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'board_scan = cc_perception.node:main',
            'perception_offline = cc_perception.offline:main',
        ],
    },
)
