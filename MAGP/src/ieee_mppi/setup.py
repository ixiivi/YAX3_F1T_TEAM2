from setuptools import setup

package_name = 'ieee_mppi'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yunsang',
    maintainer_email='gkgk0119gmail@gmail.com',
    description='MPPI drive controller for the IEEE 2027 race',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mppi_controller = ieee_mppi.mppi_controller:main',
        ],
    },
)
