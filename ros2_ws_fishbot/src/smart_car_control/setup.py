from setuptools import find_packages, setup

package_name = 'smart_car_control'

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
        'Control package that converts perception outputs into cmd_vel.'
    ),
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'behavior_controller_node = '
            'smart_car_control.behavior_controller_node:main',
        ],
    },
)
