from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    root=Path(get_package_share_directory('visual_guide'))
    ros_gz=Path(get_package_share_directory('ros_gz_sim'))
    world=LaunchConfiguration('world')
    weights=LaunchConfiguration('weights')
    device=LaunchConfiguration('device')
    display=LaunchConfiguration('display')
    gazebo=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(ros_gz/'launch/gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -v 3 ', world]}.items())
    bridge=Node(package='ros_gz_bridge',executable='parameter_bridge',
                parameters=[{'config_file':str(root/'config/bridge.yaml')}],
                output='screen')
    follower=Node(package='visual_guide',executable='follower',output='screen',
                  parameters=[{'use_sim_time':True,'weights':ParameterValue(weights,value_type=str),
                               'device':ParameterValue(device,value_type=str),'display':ParameterValue(display,value_type=bool)}])
    return LaunchDescription([
        DeclareLaunchArgument('world',default_value=str(root/'worlds/guide.sdf')),
        DeclareLaunchArgument('weights',default_value='yolov8n.pt'),
        DeclareLaunchArgument('device',default_value='cpu'),
        DeclareLaunchArgument('display',default_value='false'),
        gazebo,bridge,follower,
    ])
