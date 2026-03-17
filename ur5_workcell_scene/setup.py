from setuptools import find_packages, setup

package_name = 'ur5_workcell_scene'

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
    maintainer='thawatchai',
    maintainer_email='thawatchai@todo.todo',
    description='UR5 workcell scene objects for RViz and MoveIt',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sim_collision_object_node = ur5_workcell_scene.sim_collision_object_node:main',
            'sim_object_marker_node = ur5_workcell_scene.sim_object_marker_node:main',
            'logical_pick_object_node = ur5_workcell_scene.logical_pick_object_node:main',
        ],
    },
)