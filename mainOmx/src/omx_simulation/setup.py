"""Install the offline OMX twin through ament_python."""
from glob import glob

from setuptools import setup

setup(
    name='omx_simulation',
    version='0.1.0',
    packages=['omx_simulation'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/omx_simulation']),
        ('share/omx_simulation',
         ['package.xml', 'README.md', 'VALIDATION.md', 'TODO.md', 'CHANGELOG.md']),
        ('share/omx_simulation/assets', glob('assets/*.stl') + ['assets/mat_repeat.png']),
        ('share/omx_simulation/configs', glob('configs/*.json')),
    ],
    zip_safe=False,
)
