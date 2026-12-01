"""April 7 Velodyne map profile on the current mapper and sensor topics."""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("elevation_mapping")) / "config"
    with (config / "elevation_maps/long_range.yaml").open(encoding="utf-8") as file:
        terrain = yaml.safe_load(file)["elevation_mapping"]["ros__parameters"]
    # Map geometry, fusion and ray cleanup from cd2bc3d. Age expiry came later.
    terrain.update(
        length_in_x=40.0, length_in_y=40.0, resolution=0.15,
        min_variance=0.01, max_variance=0.05, mahalanobis_distance_threshold=3.5,
        multi_height_noise=0.01, fused_map_publishing_rate=20.0,
        enable_visibility_cleanup=True, scanning_duration=0.01,
        remove_penetrated_points_rate=5.0, visibility_cleanup_rate=10.0,
        max_cell_age=0.0,
        use_lower_return_for_visibility=True,
    )
    return LaunchDescription([Node(
        package="elevation_mapping", executable="elevation_mapping_node",
        name="elevation_mapping", output="screen", parameters=[
            str(config / "robots/velodyne_static.yaml"), terrain,
            str(config / "sensor_processors/RSLidar-32.yaml"),
            str(config / "postprocessing/postprocessor_pipeline.yaml"),
        ],
    )])
