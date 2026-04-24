from setuptools import find_packages, setup


package_name = 'smart_car_hardware'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wangx',
    maintainer_email='wangx@todo.todo',
    description='Hardware adapter package for the smart car chassis.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'chassis_adapter_node = smart_car_hardware.chassis_adapter_node:main',
        ],
    },
)
