from glob import glob

from setuptools import find_packages, setup

package_name = 'pillapilla'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config',
         glob('config/*.yaml') + glob('config/*.png') + glob('config/*.jpg')),
        # Script para jugar por terminal: ros2 run pillapilla jugar_ladron
        ('lib/' + package_name, ['scripts/jugar_ladron']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Equipo pilla-pilla',
    maintainer_email='todo@todo.todo',
    description='Juego pilla-pilla con dos TurtleBot 4: ladrón y poli.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ladron = pillapilla.ladron:main',
        ],
    },
)
