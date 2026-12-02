"""Mundo en L + TurtleBot3 Burger + puentes de ROS 2 Jazzy / Gazebo Harmonic.

Se usa el launch oficial de ROBOTIS para spawn y publicacion del estado,
pero un escenario local reproducible en lugar de empty_world.world.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    mundo = str(Path(__file__).resolve().with_name('esquina_l.sdf'))
    if not Path(mundo).is_file():
        raise FileNotFoundError(f'Mundo no encontrado: {mundo}')

    turtlebot_launch_dir = Path(get_package_share_directory('turtlebot3_gazebo')) / 'launch'
    gazebo_launch_dir = Path(get_package_share_directory('ros_gz_sim')) / 'launch'
    archivo_gazebo = str(gazebo_launch_dir / 'gz_sim.launch.py')
    recursos = str(Path(get_package_share_directory('turtlebot3_gazebo')) / 'models')

    return LaunchDescription([
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', recursos),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(archivo_gazebo),
            launch_arguments={
                'gz_args': f'-r -s -v2 {mundo}',
                'on_exit_shutdown': 'true',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(archivo_gazebo),
            launch_arguments={'gz_args': '-g -v2'}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(turtlebot_launch_dir / 'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(turtlebot_launch_dir / 'spawn_turtlebot3.launch.py')),
            launch_arguments={'x_pose': '0.0', 'y_pose': '0.0'}.items(),
        ),
    ])
