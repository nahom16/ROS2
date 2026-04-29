from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable, ExecuteProcess
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    pkg_share = get_package_share_directory('robo_waiter')

    # Paths
    models_path = os.path.join(pkg_share, 'models')
    world_path = os.path.join(pkg_share, 'world', 'qr_wall.world')

    return LaunchDescription([

        # 1. Export model path for Gazebo
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=models_path + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', '')
        ),

        # 2. Launch gz sim with your world
        ExecuteProcess(
            cmd=['gz', 'sim', world_path],
            output='screen'
        ),
    ])
