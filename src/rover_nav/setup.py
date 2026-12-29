from glob import glob

from setuptools import setup

package_name = 'rover_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    package_data={package_name: ['*.npz']},
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nikhil Kapalavai',
    maintainer_email='nikhilkapalavai@users.noreply.github.com',
    description='Obstacle avoidance and navigation for the rover.',
    license='Proprietary',
    entry_points={'console_scripts': [
        'mission = rover_nav.mission_node:main',
        'navigator = rover_nav.navigator_node:main',
        'safety = rover_nav.safety_node:main',
        'talk = rover_nav.talk:main',
        'wander = rover_nav.wander_node:main',
    ]},
)
