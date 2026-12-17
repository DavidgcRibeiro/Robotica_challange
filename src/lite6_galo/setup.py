from glob import glob

from setuptools import find_packages, setup

package_name = 'lite6_galo'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'INTERFACE.md']),
        ('share/' + package_name + '/casos', glob('casos/*.json')),
        ('share/' + package_name + '/casos_t07', glob('casos_t07/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tomas',
    maintainer_email='tomas@example.com',
    description='Jogo do galo com o Lite 6: regras, interface, plano físico e registo.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'play = lite6_galo.play:main',
            'run_casos = lite6_galo.run_casos:main',
            'run_t07 = lite6_galo.run_t07:main',
            'analisar_registo = lite6_galo.analisar_registo:main',
            'gui = lite6_galo.gui:main',
        ],
    },
)
