import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

HERE = os.path.dirname(os.path.realpath(__file__))
LEGS = ['lf', 'lm', 'lr', 'rf', 'rm', 'rr']


def generate_launch_description():
    with open(os.path.join(HERE, 'hexapod.urdf')) as f:
        urdf = f.read().replace('MESH_DIR', 'file://' + os.path.join(HERE, 'meshes'))
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r ' + os.path.join(HERE, 'world.sdf')}.items())
    topics = [f'/hex/{l}_{p}_joint@std_msgs/msg/Float64]gz.msgs.Double'
              for l in LEGS for p in ('coxa', 'femur', 'tibia')]
    return LaunchDescription([
        gz,
        Node(package='ros_gz_sim', executable='create',
             arguments=['-string', urdf, '-name', 'hexapod', '-z', '0.08']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=topics),
    ])
