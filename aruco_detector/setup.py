from setuptools import setup, find_packages

package_name = 'aruco_detector'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # ament resource index marker — MUST exist for ROS 2 to find the package
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            ['launch/aruco_detector.launch.py',
             'launch/aruco_navigator.launch.py',
             'launch/aruco_full.launch.py']),
        ('share/' + package_name + '/config',
            ['config/params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='you@example.com',
    description='ArUco marker detector with 6-DOF pose estimation',
    license='MIT',
    entry_points={
        'console_scripts': [
            # Format: <executable_name> = <package>.<module>:<function>
            'aruco_detector_node = aruco_detector.aruco_detector_node:main',
            'aruco_navigator_node = aruco_detector.aruco_navigator_node:main',
        ],
    },
)
