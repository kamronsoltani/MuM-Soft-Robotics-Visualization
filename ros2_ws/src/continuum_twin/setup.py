from glob import glob

from setuptools import find_packages, setup

package_name = 'continuum_twin'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/meshes', glob('meshes/*')),
        ('share/' + package_name + '/scripts', glob('scripts/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kamron',
    maintainer_email='user@todo.todo',
    description='RViz digital twin for a 4-IMU vertical continuum soft robot.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'twin_node = continuum_twin.twin_node:main',
            'servo_keyboard = continuum_twin.servo_keyboard:main',
            'shape_estimator = continuum_twin.shape_estimator:main',
            'calibration_logger = continuum_twin.calibration_logger:main',
            'servo_kinematics = continuum_twin.servo_kinematics:main',
            'damping_controller = continuum_twin.damping_controller:main',
            'tuning_gui = continuum_twin.tuning_gui:main',
            'tip_goal_controller = continuum_twin.tip_goal_controller:main',
            'fit_servo_jacobian = continuum_twin.fit_servo_jacobian:main',
            'split_stl_segments = continuum_twin.split_stl_segments:main',
        ],
    },
)
