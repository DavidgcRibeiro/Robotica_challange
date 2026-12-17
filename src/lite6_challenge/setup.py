from setuptools import find_packages, setup

package_name = 'lite6_challenge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/challenge.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='group',
    maintainer_email='cazevedo@ipn.pt',
    description='Final Challenge: board frame, square poses and board registration (Robotics 02000537).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'register_board = lite6_challenge.register_board:main',
            'goto_square = lite6_challenge.goto_square:main',
            'pick_place = lite6_challenge.executor:main',
            'singular_test = lite6_challenge.singular_test:main',
            'operador = lite6_challenge.operador:main',
            'analisar_velocidade = lite6_challenge.velocity_check:main',
            'levantamento = lite6_challenge.survey:main',
        ],
    },
)