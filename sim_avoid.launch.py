import os
import xml.etree.ElementTree as ET
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

HERE = os.path.dirname(os.path.realpath(__file__))
LEGS = ['lf', 'lm', 'lr', 'rf', 'rm', 'rr']


def generate_launch_description():
    world = os.path.join(HERE, 'world_rooms.sdf')
    world_name = ET.parse(world).getroot().find('world').get('name')
    with open(os.path.join(HERE, 'hexapod.urdf')) as f:
        urdf = f.read().replace('MESH_DIR', 'file://' + os.path.join(HERE, 'meshes'))
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r ' + world}.items())
    topics = ['/hex/' + l + '_' + p + '_joint@std_msgs/msg/Float64]gz.msgs.Double'
              for l in LEGS for p in ('coxa', 'femur', 'tibia')]
    # extra: robot position, so avoid.py knows where it is
    topics.append('/world/' + world_name + '/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V')
    return LaunchDescription([
        gz,
        Node(package='ros_gz_sim', executable='create',
             arguments=['-string', urdf, '-name', 'hexapod', '-z', '0.08']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=topics),
    ])
