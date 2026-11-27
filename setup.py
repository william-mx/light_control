from glob import glob

from setuptools import setup

package_name = 'light_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*_launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='William Engel',
    maintainer_email='william.engel@mdynamix.de',
    description='ROS 2 control of MXcarkit vehicle lights and the RGB status LED.',
    license='TODO',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['switch_lights_on = light_control.switch_lights_on:main']},
)
