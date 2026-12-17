from setuptools import find_packages, setup

package_name = 'cc_game'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={package_name: ['web/*.html']},    # the play --ui page
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ME206A team',
    maintainer_email='todo@todo.todo',
    description='Chinese-checkers rules, greedy player and game orchestrator',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'play = cc_game.play:main',
            'simulate = cc_game.sim:main',
        ],
    },
)
