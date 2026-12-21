from glob import glob

from setuptools import find_packages, setup

package_name = 'atmo_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/lua', glob('lua/*.lua')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ttanh',
    maintainer_email='trananh260697@gmail.com',
    description='Bộ điều khiển cho robot bay–chạy biến hình',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'atmo_mission = atmo_control.common.mission_node:main',
            'offline_sim = atmo_control.tools.offline_sim:main',
            'plot_log = atmo_control.tools.plot_log:main',
            'atmo_viz = atmo_control.tools.viz_node:main',
            'kill_sim = atmo_control.tools.kill_sim:main',
        ],
    },
)
