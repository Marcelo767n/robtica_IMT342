from collections import defaultdict
from pathlib import Path

from setuptools import find_packages, setup

package = 'irb120_vision'
assets = defaultdict(list)
for directory in ('config', 'launch', 'fixtures'):
    for path in sorted(Path(directory).rglob('*')):
        if path.is_file() and not any(part.startswith('.') or part == '__pycache__'
                                      for part in path.parts):
            assets[str(Path('share', package, path.parent))].append(str(path))

setup(
    name=package,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
        *assets.items(),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Equipo IMT-342',
    maintainer_email='equipo.imt342@example.com',
    description='Lectura de color mediante imágenes en la estación CW del IRB 120.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'captura = irb120_vision.captura:main',
        'banco = irb120_vision.banco:main',
    ]},
)
