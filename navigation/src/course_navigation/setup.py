from setuptools import find_packages, setup

package_name = 'course_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', ['config/preparation_scope.json', 'config/preflight_bridge.yaml',
             'config/mapping.yaml', 'config/mapping.rviz']),
        ('share/' + package_name + '/launch',
            ['launch/sim_preflight.launch.py', 'launch/nav2_velocity_route.launch.py',
             'launch/mapping.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wang',
    maintainer_email='wang@todo.todo',
    description='Independent navigation simulation and velocity arbitration',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'workspace_check = course_navigation.workspace_check:main',
            'velocity_arbiter = course_navigation.velocity_arbiter:main'
        ],
    },
)
