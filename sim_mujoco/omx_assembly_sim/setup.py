from glob import glob
import os

from setuptools import setup

package_name = 'omx_assembly_sim'


def tree(src):
    """Install the src directory tree as share/<pkg>/src."""
    out = []
    for root, _, files in os.walk(src):
        if files:
            out.append((os.path.join('share', package_name, root),
                        [os.path.join(root, f) for f in files]))
    return out


setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ] + tree('models'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sungyong',
    maintainer_email='tbd@example.com',
    extras_require={'test': ['pytest']},
    description='OMX-F 2대 공중 블럭 조립 시뮬레이션 (MuJoCo) + 리더 원격조작',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'sim = omx_assembly_sim.teleop_sim:main',
        ],
    },
)
