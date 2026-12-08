from setuptools import find_packages, setup

package_name = 'cc_mpc'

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
    description='Constrained LTV-MPC for the precision segments (own dense ADMM QP solver)',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mpc_controller = cc_mpc.node:main',
            'mpc_sim = cc_mpc.sim:main',
        ],
    },
)
