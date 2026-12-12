"""Install the OMX assembly perception and controller through ament_python."""
from setuptools import setup

setup(
    name='omx_assembly',
    version='0.1.0',
    packages=['omx_assembly'],
    package_data={'omx_assembly': ['gripper_reference.json']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/omx_assembly']),
        ('share/omx_assembly', ['package.xml', 'README.md', 'TODO.md', 'CHANGELOG.md', 'HANDOFF.md']),
    ],
    zip_safe=False,
)
