"""Experimental Velodyne mapping with longer bounded cell retention."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory("elevation_mapping"), "config")
    with open(os.path.join(config, "elevation_maps/long_range.yaml"), encoding="utf-8") as file:
        map_parameters = yaml.safe_load(file)["elevation_mapping"]["ros__parameters"]
    map_parameters["max_cell_age"] = ParameterValue(
        LaunchConfiguration("max_cell_age"), value_type=float)
    parameters = [
        os.path.join(config, "robots/velodyne_static.yaml"),
        map_parameters,
        os.path.join(config, "sensor_processors/RSLidar-32.yaml"),
        os.path.join(config, "postprocessing/postprocessor_pipeline.yaml"),
    ]
    return LaunchDescription([
        DeclareLaunchArgument(
            "max_cell_age", default_value="15.0",
            description="Maximum age of an unobserved cell in seconds"),
        DeclareLaunchArgument(
            "publish_sensor_observations", default_value="false",
            description="Export fresh Velodyne evidence; does not start the input filter"),
        Node(
            package="elevation_mapping",
            executable="elevation_mapping_node",
            name="elevation_mapping",
            output="screen",
            parameters=parameters + [{
                "sensor_observations.enabled": ParameterValue(
                    LaunchConfiguration("publish_sensor_observations"), value_type=bool),
            }],
        ),
    ])
