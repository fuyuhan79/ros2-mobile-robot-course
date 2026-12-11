from setuptools import find_packages, setup
from glob import glob
package_name = 'nav_car'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/'+package_name+'/launch', glob('launch/*launch.[pxy][yma]*')),
        ('share/'+package_name+'/sdf',glob('sdf/*.*')),
        ('share/'+package_name+'/urdf',glob('urdf/*.urdf')),
        ('share/'+package_name+'/config',glob('config/*.lua')),
        ('share/'+package_name+'/param',glob('param/*')),
        ('share/'+package_name+'/map/slam_toolbox',glob('map/slam_toolbox/*')),
        ('share/'+package_name+'/map/cartographer',glob('map/cartographer/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lala',
    maintainer_email='lala@todo.todo',
    description='TODO: Package description',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'nav_test = nav_car.nav_test:main',
            'path_planner = nav_car.path_planner:main',
            'Astar = nav_car.Astar:main',
        ],
    },
)
