from glob import glob

from setuptools import setup

package_name = 'rover_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/resource', glob('resource/*.urdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nikhil Kapalavai',
    maintainer_email='nikhilkapalavai@users.noreply.github.com',
    description='Runs the rover in the Webots simulator and connects it to ROS 2.',
    license='Proprietary',
)
