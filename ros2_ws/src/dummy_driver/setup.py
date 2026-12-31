from setuptools import setup

package_name = 'dummy_driver'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
         ['launch/board.launch.py', 'launch/grasp.launch.py', 'launch/replay.launch.py']),
        ('share/' + package_name + '/data', ['data/rest_record.json']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='liaoliusheng',
    maintainer_email='liaoliusheng@users.noreply.github.com',
    description='ROS 2 bridge to the Dummy V2 K230 friendly REPL.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'observe_ref = dummy_driver.observation:main',
            'board_bridge = dummy_driver.joint_state_node:main',
            'fake_joint_states = dummy_driver.fake_joint_states:main',
            'trajectory_bridge = dummy_driver.trajectory_bridge:main',
            'gripper_node = dummy_driver.gripper_node:main',
            'grasp_node = dummy_driver.grasp_node:main',
            'camera_replay = dummy_driver.camera_replay:main',
            'camera_live = dummy_driver.camera_live:main',
        ],
    },
)
