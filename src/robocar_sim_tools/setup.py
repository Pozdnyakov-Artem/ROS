from glob import glob

from setuptools import find_packages, setup

package_name = 'robocar_sim_tools'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/profiles', glob('profiles/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Egor Kolosov',
    maintainer_email='kolosovegor06@gmail.com',
    description='Помехи для симулятора: камера, лидар, одометрия и IMU как на настоящей трассе',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'disturb = robocar_sim_tools.node:main',
        ],
    },
)
