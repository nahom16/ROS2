from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'robo_chef'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch/*')))
    ],
    package_data={'': ['py.typed'], 'robo_chef': ['order_ui.html']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='roboticslab',
    maintainer_email='roboticslab@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'grab_part = robo_chef.grab_part_inital:main', 
            'state_machine = robo_chef.state_machine:main',
            'qr_detector = robo_chef.qr_arm:main',
            'order_server = robo_chef.order_server:main',
        ],
    },
)
