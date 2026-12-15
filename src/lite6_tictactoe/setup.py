from setuptools import find_packages, setup

package_name = 'lite6_tictactoe'
MODELS = ('tictactoe_board', 'mark_x', 'mark_o')

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + [
        ('share/' + package_name + '/models/' + m, ['models/' + m + '/model.sdf', 'models/' + m + '/model.config'])
        for m in MODELS
    ] + [
        ('share/' + package_name + '/models/' + m + '/meshes', ['models/' + m + '/meshes/' + m + '.stl'])
        for m in MODELS if m.startswith('mark_')
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cazevedo',
    maintainer_email='cazevedo@ipn.pt',
    description='The tic-tac-toe board and marks of the Robotics challenge, for Gazebo and for printing.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'spawn_board = lite6_tictactoe.spawn_board:main',
            'spawn_mark = lite6_tictactoe.spawn_mark:main',
            'make_models = lite6_tictactoe.make_models:main',
        ],
    },
)
