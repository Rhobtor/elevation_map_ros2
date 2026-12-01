"""Run with ROS_DOMAIN_ID isolated and ROS_LOCALHOST_ONLY=1."""
import signal
import subprocess
import tempfile

import rclpy
from rcl_interfaces.srv import GetParameters, ListParameters


def mapper_parameters(node, launch, *arguments):
    with tempfile.TemporaryFile(mode="w+") as output:
        process = subprocess.Popen(
            ["ros2", "launch", "elevation_mapping", launch, *arguments],
            stdout=output, stderr=subprocess.STDOUT,
        )
        try:
            list_client = node.create_client(ListParameters, "/elevation_mapping/list_parameters")
            get_client = node.create_client(GetParameters, "/elevation_mapping/get_parameters")
            assert list_client.wait_for_service(timeout_sec=15), "Mapper did not start"
            request = ListParameters.Request()
            request.depth = 0
            future = list_client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10)
            assert future.result() is not None, "Listing mapper parameters timed out"
            names = sorted(future.result().result.names)
            request = GetParameters.Request()
            request.names = names
            future = get_client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10)
            assert future.result() is not None, "Reading mapper parameters timed out"
            return dict(zip(names, future.result().values))
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
                raise RuntimeError("Mapping launch did not stop after SIGINT")


def test_retention_launch_changes_only_maximum_age():
    rclpy.init()
    node = rclpy.create_node("velodyne_retention_launch_test")
    try:
        baseline = mapper_parameters(node, "elevationMappingVelodyne.launch.py")
        selective = mapper_parameters(node, "elevationMappingVelodyne.launch.py",
                                      "retain_ground:=true", "ground_z_in_base:=-0.42")
        assert selective["ground_memory.enabled"].bool_value
        assert selective["ground_memory.base_z"].double_value == -0.42
        assert selective["max_cell_age"] == baseline["max_cell_age"]
        assert selective["enable_visibility_cleanup"].bool_value
        experiment = mapper_parameters(node, "elevationMappingVelodyneRetention.launch.py")
        override = mapper_parameters(
            node, "elevationMappingVelodyneRetention.launch.py", "max_cell_age:=8.0")
        observed = mapper_parameters(
            node, "elevationMappingVelodyneRetention.launch.py", "publish_sensor_observations:=true")
        assert baseline["max_cell_age"].double_value == 5.0
        assert experiment["max_cell_age"].double_value == 15.0
        assert override["max_cell_age"].double_value == 8.0
        assert observed["sensor_observations.enabled"].bool_value
        assert {k: v for k, v in baseline.items() if k != "max_cell_age"} == {
            k: v for k, v in experiment.items() if k != "max_cell_age"}
        assert {k: v for k, v in experiment.items() if k != "max_cell_age"} == {
            k: v for k, v in override.items() if k != "max_cell_age"}
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_april_launch_restores_rolling_map_and_ray_cleanup_without_age_expiry():
    rclpy.init()
    node = rclpy.create_node("velodyne_april_launch_test")
    try:
        params = mapper_parameters(node, "elevationMappingVelodyneApril.launch.py")
        assert params["max_cell_age"].double_value == 0.0
        assert params["enable_visibility_cleanup"].bool_value
        assert params["visibility_cleanup_rate"].double_value == 10.0
        assert params["length_in_x"].double_value == params["length_in_y"].double_value == 40.0
        assert not params["ground_memory.enabled"].bool_value
    finally:
        node.destroy_node()
        rclpy.shutdown()
