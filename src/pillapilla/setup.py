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
        # Mundo y robot de mvsim (sim_poli.launch.py)
        ('share/' + package_name + '/mundos', glob('mundos/*.xml')),
        # Mapas hechos con SLAM (ros2 run pillapilla guardar_mapa)
        ('share/' + package_name + '/mapas', glob('mapas/*.yaml') + glob('mapas/*.pgm')),
        # Scripts: ros2 run pillapilla jugar_ladron / guardar_mapa
        ('lib/' + package_name, ['scripts/jugar_ladron', 'scripts/guardar_mapa']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Equipo pilla-pilla',
    maintainer_email='todo@todo.todo',
    description='Juego pilla-pilla con dos TurtleBot (2 en real): ladrón y poli.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ladron = pillapilla.ladron:main',
            'poli = pillapilla.poli:main',
            'marcadores = pillapilla.marcadores:main',
            'calibrar_verde = pillapilla.calibrar_verde:main',
            'teleop_teclado = pillapilla.teleop_teclado:main',
        ],
    },
)
