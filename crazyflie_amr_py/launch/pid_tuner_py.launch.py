
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    measurement_only = LaunchConfiguration('measurement_only')

    crazyflie_launch = IncludeLaunchDescription(
      PythonLaunchDescriptionSource([os.path.join(
         get_package_share_directory('crazyflie'), 'launch'),
         '/launch_amr_lab.py'])
    )

    fly_node = Node(
        package='crazyflie_amr_py',
        namespace='',
        executable='fly_node',
        name='fly_node',
        condition=UnlessCondition(measurement_only),
        parameters=[{
            'thrust': ParameterValue(LaunchConfiguration('thrust'), value_type=float),
            'max_run_s': ParameterValue(LaunchConfiguration('max_run_s'), value_type=float),
        }]
    )

    pid_tuner = Node(
        package='crazyflie_amr_py',
        namespace='',
        executable='pid_tuner',
        name='pid_tuner',
        parameters=[{'measurement_only': ParameterValue(measurement_only, value_type=bool)}]
    )

    return LaunchDescription([
        DeclareLaunchArgument('measurement_only', default_value='true',
                              description='Record IMU data without arming or changing gains'),
        DeclareLaunchArgument('thrust', default_value='55000.0',
                              description='Constant legacy thrust command during tuning'),
        DeclareLaunchArgument('max_run_s', default_value='30.0',
                              description='Maximum seconds of nonzero thrust before stopping'),
        crazyflie_launch,
        fly_node,
        pid_tuner
    ])


