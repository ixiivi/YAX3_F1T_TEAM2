from glob import glob

from setuptools import setup

package_name = 'ieee_aslam'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.lua')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('lib/' + package_name, glob('scripts/*.sh')),     # ros2 run ieee_aslam <script>.sh
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yunsang',
    maintainer_email='gkgk0119gmail@gmail.com',
    description='Cartographer localization for the IEEE 2027 race',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'carto_bridge = ieee_aslam.carto_bridge:main',
            'align_map = ieee_aslam.align_map:main',
        ],
    },
)
