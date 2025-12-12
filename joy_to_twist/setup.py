from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'joy_to_twist'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name), glob('launch/*.launch.py'))
    ],

    # 나중에 다른 사람이 패키지 인스톨할 때 필요한 의존성 알려줌
    install_requires=['setuptools', 'rclpy', 'sensor_msgs', 'geometry_msgs'],
    zip_safe=True,
    maintainer='hr',
    maintainer_email='hr@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'joy_to_twist = joy_to_twist.joy_to_twist:main',
        ],
    },
)
