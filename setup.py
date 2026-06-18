from setuptools import find_packages, setup

package_name = 'nero_vr_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/vr_teleop.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='Meta Quest 3 VR teleoperation for Nero dual-arm robot',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vr_teleop = nero_vr_teleop.dual_teleop:main',
            'calibrate = nero_vr_teleop.calibration_helper:main',
            'calibrate_vr = nero_vr_teleop.calibrate_vr:main',
            'test_vr_connection = nero_vr_teleop.vr_connection_test:main',
            'test_pose_directions = nero_vr_teleop.test_pose_directions:main',
        ],
    },
)
