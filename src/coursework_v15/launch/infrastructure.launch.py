from pathlib import Path
import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch(context):
    own = Path(__file__).resolve().parents[1]
    gazebo = Path(get_package_share_directory('ardupilot_gazebo'))
    sitl = Path(get_package_share_directory('ardupilot_sitl'))
    gz_ros = Path(get_package_share_directory('ros_gz_sim'))
    resources = [str(own / 'assets/models'), str(gazebo / 'models'),
                 str(gazebo.parent)]
    for key in ('GZ_SIM_RESOURCE_PATH', 'GZ_FILE_PATH', 'SDF_PATH'):
        os.environ[key] = ':'.join(resources + [os.environ.get(key, '')])
    os.environ['GZ_VERSION'] = 'harmonic'
    source = (own / 'assets/models/iris_coursework/model.sdf').read_text()
    source = source.replace('model://iris_with_standoffs', str(gazebo / 'models/iris_with_standoffs'))
    source = source.replace('model://lidar_coursework', str(own / 'assets/models/lidar_coursework/model.sdf'))
    run_dir = Path(LaunchConfiguration('run_dir').perform(context)).resolve()
    run_dir.mkdir(parents=True, exist_ok=True)
    input_sdf = run_dir / 'robot_source.sdf'
    input_sdf.write_text(source)
    converted = subprocess.run(['gz', 'sdf', '-p', str(input_sdf)],
                               text=True, capture_output=True, check=True).stdout
    converted = converted.replace('package://ardupilot_gazebo/', str(gazebo) + '/')
    converted_sdf = run_dir / 'robot_resolved.sdf'
    converted_sdf.write_text(converted)
    bridge = (own / 'config/bridge.yaml').read_text().replace('{{ world_name }}', 'maze').replace('{{ robot_name }}', 'iris')
    bridge_file = run_dir / 'bridge_resolved.yaml'
    bridge_file.write_text(bridge)
    world = LaunchConfiguration('world').perform(context)
    world_file = Path(world).resolve() if world else own / 'assets/maze.sdf'
    defaults = ','.join(str(sitl / 'config/default_params' / name)
                        for name in ('copter.parm', 'gazebo-iris.parm', 'dds_udp.parm', 'dds_use_ns.parm'))
    default_args = dict(command='arducopter', model='json', defaults=defaults,
                        synthetic_clock='True', transport='udp4', port='2019',
                        wipe='True', speedup='1', slave='0', instance='0', sysid='1',
                        sim_address='127.0.0.1', master='tcp:127.0.0.1:5760',
                        sitl='127.0.0.1:5501', out='127.0.0.1:14550',
                        micro_ros_agent_ns='iris', use_instance_dir='False')
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gz_ros / 'launch/gz_sim.launch.py')),
            launch_arguments={'gz_args': '-v2 -s -r ' + str(world_file)}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gz_ros / 'launch/gz_sim.launch.py')),
            launch_arguments={'gz_args': '-v2 -g --gui-config ' + str(own/'config/gui.config')}.items(), condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', str(own / 'rviz/coursework.rviz')],
             parameters=[{'use_sim_time': True}], output='screen',
             condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': converted, 'use_sim_time': True}], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': str(bridge_file)}], output='screen'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(sitl / 'launch/sitl_dds_udp.launch.py')),
                                 launch_arguments=default_args.items()),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'maze', '-name', 'iris', '-file', str(converted_sdf),
                        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                        '-z', '0.2', '-Y', '0.0']),
        Node(package='coursework_v15', executable='sensors', output='screen',
             parameters=[{'use_sim_time': True, 'sensor_height_m': 0.35}],
             condition=IfCondition(LaunchConfiguration('mapping'))),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             parameters=[str(own / 'config/slam.yaml'), {'use_sim_time': True}], output='screen',
             condition=IfCondition(LaunchConfiguration('mapping'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('mapping', default_value='true'),
        DeclareLaunchArgument('world', default_value=''),
        DeclareLaunchArgument('x', default_value='8.7'),
        DeclareLaunchArgument('y', default_value='3.0'),
        DeclareLaunchArgument('run_dir', default_value=str(Path(tempfile.gettempdir()) / 'coursework_v15')),
        OpaqueFunction(function=_launch),
    ])
