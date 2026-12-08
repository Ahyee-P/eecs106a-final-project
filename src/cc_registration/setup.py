from setuptools import find_packages, setup

package_name = 'cc_registration'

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
    description='Board registration from ArUco tags (Phase 3)',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'board_registration = cc_registration.node:main',
            'evaluate_registration = cc_registration.evaluate:main',
            'check_registration = cc_registration.check_registration:main',
        ],
    },
)
