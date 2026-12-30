from glob import glob

from setuptools import setup

package_name = 'rover_bench'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    package_data={package_name: ['*.html']},
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nikhil Kapalavai',
    maintainer_email='nikhilkapalavai@users.noreply.github.com',
    description='Runs and scores the rover on test courses.',
    license='Proprietary',
    entry_points={'console_scripts': [
        'benchmark = rover_bench.benchmark:main',
        'dashboard = rover_bench.dashboard:main',
        'map_and_drive = rover_bench.map_and_drive:main',
        'map_check = rover_bench.map_check:main',
        'mission_check = rover_bench.mission_check:main',
        'report = rover_bench.report:main',
        'wander_check = rover_bench.wander_check:main',
    ]},
)
