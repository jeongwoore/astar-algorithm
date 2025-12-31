from setuptools import setup
import os
from glob import glob

package_name = 'my_turtle_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
    ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'config'),
     [f for f in glob('config/*') if os.path.isfile(f)]),
    (os.path.join('share', package_name, 'launch'),
     [f for f in glob('launch/*.launch.py') if os.path.isfile(f)]),
],


    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='seo',
    maintainer_email='seo@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pure_pursuit = my_turtle_pkg.pure_pursuit:main',
            'circle_turtle = my_turtle_pkg.circle_turtle:main',
            'pure_pursuit_param = my_turtle_pkg.pure_pursuit_param:main',
            'pure_pursuit_test = my_turtle_pkg.pure_pursuit_test:main',
            'map_reader = my_turtle_pkg.map_reader:main',
            'pose_goal = my_turtle_pkg.pose_goal:main',
            'node_astar = my_turtle_pkg.node_astar:main',
            'astar_algorithm = my_turtle_pkg.astar_algorithm:main',
        ],
    },
)
