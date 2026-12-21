from setuptools import find_packages, setup

package_name = 'robocar_platform'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Egor Kolosov',
    maintainer_email='kolosovegor06@gmail.com',
    description='Прослойка между защитным остановом и robocar_runtime r6, имитация runtime',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'platform = robocar_platform.node:main',
            'fake_runtime = robocar_platform.fake_runtime:main',
            'camera = robocar_platform.camera:main',
        ],
    },
)
