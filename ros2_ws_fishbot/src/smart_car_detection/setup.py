from setuptools import find_packages, setup

package_name = 'smart_car_detection'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wangx',
    maintainer_email='wangx@todo.todo',
    description='Environment perception package for YOLO-style scene classification.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'environment_detector_node = smart_car_detection.environment_detector_node:main',
            'dataset_capture_node = smart_car_detection.dataset_capture_node:main',
            'yolo_dataset_validator = smart_car_detection.yolo_dataset_validator:main',
        ],
    },
)
