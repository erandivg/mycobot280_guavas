from setuptools import setup
from glob import glob

package_name = 'mycobot_gripper'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Erandi Vega',
    description='Gripper MG996R en el ATOM del myCobot 280 M5',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gripper_node = mycobot_gripper.gripper_node:main',
            'gripper_test = mycobot_gripper.gripper_test:main',
        ],
    },
)
