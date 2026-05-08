import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'openvins_aas_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Luis Messias',
    maintainer_email='luisfelipe_messias@hotmail.com',
    description=(
        'OpenVINS launcher and odometry evaluator for the Aerial Autonomy '
        'Stack (AAS) simulation.'
    ),
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'plot_error = openvins_aas_bridge.plot_error:main',
            'drone_commander = openvins_aas_bridge.drone_commander:entry_point',
        ],
    },
)
