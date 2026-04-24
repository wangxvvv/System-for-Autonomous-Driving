from setuptools import find_packages, setup

package_name = 'smart_car_lane'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wangx',
    maintainer_email='wangx@todo.todo',
    description=(
        'Lane perception package for camera-based lane offset estimation.'
    ),
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'lane_detector_node = smart_car_lane.lane_detector_node:main',
        ],
    },
)
