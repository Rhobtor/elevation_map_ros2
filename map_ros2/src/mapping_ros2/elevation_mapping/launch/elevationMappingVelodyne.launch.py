import os
import launch
import launch.actions
import launch.launch_description_sources
import launch.substitutions
import launch_ros.actions
from launch_ros.parameter_descriptions import ParameterValue
from launch.conditions import IfCondition
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    share_dir = get_package_share_directory('elevation_mapping')
    config_dir = os.path.join(share_dir, 'config')
    list_params = []
    for filee in ["robots/velodyne_static.yaml", "elevation_maps/long_range.yaml", "sensor_processors/RSLidar-32.yaml", "postprocessing/postprocessor_pipeline.yaml"]:
        list_params.append(os.path.join(config_dir, filee))

    return launch.LaunchDescription(
        [
            launch.actions.DeclareLaunchArgument(
                'retain_ground', default_value='false', choices=['true', 'false'],
                description='Keep measured ground elevations in the rolling map'),
            launch.actions.DeclareLaunchArgument(
                'ground_z_in_base', condition=IfCondition(launch.substitutions.LaunchConfiguration('retain_ground')),
                description='Measured Z of level ground in base_link, in metres (required for retention)'),
            launch.actions.DeclareLaunchArgument(
                'publish_sensor_observations', default_value='false',
                description='Export fresh Velodyne evidence; does not start the input filter'),
            launch_ros.actions.Node(
                package='elevation_mapping',
                executable='elevation_mapping_node',
                name='elevation_mapping',
                output='screen',
                parameters=list_params + [{
                    'ground_memory.enabled': ParameterValue(
                        launch.substitutions.LaunchConfiguration('retain_ground'), value_type=bool),
                    'ground_memory.base_z': ParameterValue(
                        launch.substitutions.LaunchConfiguration('ground_z_in_base', default='0.0'), value_type=float),
                    'sensor_observations.enabled': ParameterValue(
                        launch.substitutions.LaunchConfiguration('publish_sensor_observations'),
                        value_type=bool),
                }],
            ),
            #launch_ros.actions.Node(
            #package='robot_state_publisher',
            #executable='robot_state_publisher',
            #name='robot_state_publisher',
            #output='screen',
            #parameters=[{
            #    'robot_description': launch.substitutions.Command(['xacro', ' ', xacro_path])
            #}]
        #)
        ]
    )
