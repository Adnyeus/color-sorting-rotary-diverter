import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('itr_project_model')
    gz = os.path.join(get_package_share_directory('ros_gz_sim'),
                      'launch', 'gz_sim.launch.py')
    world = os.path.join(pkg, 'worlds', 'itr_world_sort.sdf')
    urdf = os.path.join(pkg, 'urdf', 'ITR_projectModel_gazebo.urdf')

    return LaunchDescription([
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz),
                                 launch_arguments={'gz_args': f'-r {world}'}.items()),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'itr_world', '-name', 'itr_project', '-file', urdf]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['/arm_cmd@std_msgs/msg/Float64]gz.msgs.Double',
                        '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model']),
        Node(package='itr_project_model', executable='sweep_sequence.py', output='screen'),
    ])
