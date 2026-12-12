from setuptools import find_packages, setup

package_name = 'mbot2_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='knkzu',
    maintainer_email='knkzu@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'maze_solver = mbot2_control.maze_solver:main',
            'team_coordinator = mbot2_control.team_coordinator:main',
            'sim_reset = mbot2_control.sim_reset:main',
            'team_map_view = mbot2_control.team_map_view:main',
        ],
    },
)
