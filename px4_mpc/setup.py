from setuptools import setup, find_packages
from glob import glob
import os

package_name = 'px4_mpc'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name), glob(os.path.join('px4_mpc/launch', '*launch.[pxy][yma]*'))),
        # (os.path.join('share', package_name), glob('launch/*.[pxy][yma]*')),
        (os.path.join('share', package_name), glob(os.path.join('px4_mpc/config', '*.rviz'))),
        (os.path.join('share', package_name), glob(os.path.join('px4_mpc/config', '*.params'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jaeyoung',
    maintainer_email='jalim@ethz.ch',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
                'mpc_quadrotor = px4_mpc.mpc_quadrotor:main',
                'mpc_ground_target = px4_mpc.mpc_ground_target:main',
                'whale_sim = px4_mpc.whale_sim:main',
                'mpc_spacecraft = px4_mpc.mpc_spacecraft:main',
                'test_setpoints = px4_mpc.test.test_setpoints:main',
                'rviz_pos_marker = px4_mpc.rviz_pos_marker:main',
                'gz_clock_bridge = px4_mpc.gz_clock_bridge:main',
                'siyi_sim = px4_mpc.siyi_sim:main',
            'sea_lighting = px4_mpc.sea_lighting:main',
                'herelink_rc = px4_mpc.herelink_rc:main',
                'sim_status = px4_mpc.sim_status:main',
                'sea_ripples = px4_mpc.sea_ripples:main',
        ],
    },
)
