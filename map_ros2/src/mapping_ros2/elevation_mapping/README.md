# Robot-Centric Elevation Mapping

## PORT TO ROS2

This is a quick port of [Robot-Centric Elevation Mapping](https://github.com/ANYbotics/elevation_mapping) to ROS2 based on Aber-CRANC's [tf2 branch](https://github.com/Aber-CRANC/elevation_mapping/tree/tf2).
Tested in ROS2 humble.

## Remember measured ground on the local Velodyne map

For the April 7 profile **without ground calibration or age expiry**, stop the
previous mapper and run `ros2 launch elevation_mapping elevationMappingVelodyneApril.launch.py`.
It restores the `cd2bc3d` 40 x 40 m rolling map, 0.15 m cells, fusion settings,
20 Hz fusion publication setting and 10 Hz visibility cleanup on the current
executable and sensor interfaces. Old heights remain inside the rolling window
until contradicted: a new ray passing below a former obstacle removes that
height, without erasing unobserved ground elsewhere. A removed height is
also cleared when the new scan returns only significantly lower points in
that same cell, even when the height fusion filter rejects them as outliers.
The cell is then
unknown until remeasured, not automatically free. An occluded obstacle can
remain if no ray contradicts it. This profile does not change the local
controller's separate obstacle memory.

The usual launch supports opt-in selective retention. Measure the signed height of
level ground in `base_link` first (metres; normally negative when the origin is
above ground). With the previous mapper stopped and navigation inhibited:

```bash
source /opt/ros/humble/setup.bash
source ~/PHD/elevation_map_ros2/install/local_setup.bash
ros2 launch elevation_mapping elevationMappingVelodyne.launch.py \
  retain_ground:=true ground_z_in_base:="${GROUND_Z_METRES:?set measured base-frame ground height}"
```

In the rolling map, a cell can outlive normal age cleanup only after agreeing
returns in separate acquisitions (at least 0.1 s apart, within 2 s), within
4 m of the base and 6 cm of the calibrated local ground plane. A scan with a
height spread exceeding 5 cm is not ground evidence. This is a geometric
heuristic, not a semantic classifier: very low objects can resemble ground and
terrain that departs from the local plane may remain unknown. New contradictory
returns revoke retention; free-space ray cleanup still applies. Other cells
expire normally. This does not fill never-observed cells, refresh timestamps,
preserve cells outside the moving window, or certify absence of obstacles.
Turn it off by omitting the arguments.

## Experimental longer Velodyne cell retention

The separate `elevationMappingVelodyneRetention.launch.py` keeps unobserved
map cells for up to 15 seconds instead of the usual 5 seconds. The usual
`elevationMappingVelodyne.launch.py` without arguments still uses 5 seconds. This is a bounded
age for every cell, **not** a ground classifier or a permanent map.

```bash
source /opt/ros/humble/setup.bash
source ~/PHD/elevation_map_ros2/install/local_setup.bash
ros2 launch elevation_mapping elevationMappingVelodyneRetention.launch.py
```

The `max_cell_age` launch argument can override the 15-second experimental
value. Run only one mapper on the shared topics. The LiDAR, point-cloud filter,
TF and Unity must be running as for the original launch. Use this experiment
for map observation with navigation stopped; it is not validated for the
physical robot or autonomous navigation.

Visibility cleanup remains enabled at 2 Hz and can remove a previous obstacle
when later sensor rays demonstrate that the space is free. Longer aging also
retains old obstacles when no such rays are available. In a synthetic isolated
test, a visible departed obstacle was cleared under both settings; an
unobserved ground cell and an occluded obstacle both remained at 10 seconds
with the experimental setting and had expired by 22 seconds. The baseline
had expired both by 10 seconds. This test is not a real moving-person trial.
The map consumers do not necessarily distinguish old terrain from a current
observation, so retained cells must not be interpreted as verified free space.
The moving 21 x 21 m map also discards areas that leave its extent.

`test/test_velodyne_retention_launch.py` compares all live parameters for the
original, experimental and overridden launches. Run it in an isolated ROS
domain with `ROS_LOCALHOST_ONLY=1` and no other mapper in that domain.

## Optional fresh Velodyne observations (Phase 0.5)

The existing mapper can export the current processed Velodyne acquisition without modifying the
historical elevation map. This is a transient observation output, not another mapper or node.
Default behavior remains unchanged: export is disabled.

```bash
source /opt/ros/humble/setup.bash
source ~/PHD/elevation_map_ros2/install/local_setup.bash
ros2 launch elevation_mapping elevationMappingVelodyne.launch.py \
  publish_sensor_observations:=true
```

The launch does **not** start the LiDAR or its filter. The installed robot configuration selects
`velodyne_cloud` on `/velodyne_points_filtered`, produced by the existing Velodyne filter from
`/velodyne_points`. Verify that chain is running first; do not start duplicate filters.
`J8_unity.launch.py` currently supplies robot/TF but does not launch that filter.
The camera input remains unchanged and cannot generate this observation output.

Parameters:

| Parameter | Default | Meaning |
|---|---|---|
| `sensor_observations.enabled` | `false` | Enable the optional output |
| `sensor_observations.source` | `velodyne_cloud` | Actual configured input-source identity; only Velodyne is supported in this phase |
| `sensor_observations.topic` | `/elevation_mapping/velodyne_observations` | Dedicated reliable, depth-10 `GridMap` output; cannot equal the historical output topic |

The source name is passed by the existing input callback binding, not inferred from a frame name.
The dedicated output represents only that source, so its acquisition key is `(configured source,
original PointCloud2 stamp)`. Equal/older stamps do not export again. They still follow the original
historical-map code, preserving the existing behavior for identical input sequences.
Failed processing does not consume an acquisition. A successfully processed empty acquisition can
publish an all-unknown observation; it is never evidence of free terrain.

Export uses points already filtered, transformed into the map frame and assigned measurement
variance. It records evidence before history-dependent height rejection/fusion. No TF, point-cloud
filtering, historical lookup or ray-clearing pipeline is duplicated.

Layers:

| Layer | Meaning |
|---|---|
| `elevation` | Highest supported processed-point Z in each current-scan cell |
| `measurement_variance` | Map-Z variance of the selected highest point; maximum variance for tied heights |
| `observation_provenance` | 1 for current sensor-supported cells, 0 elsewhere |
| `minimum_elevation` | Lowest supported processed-point Z in the same cell |
| `point_count` | Number of supported processed points; not independent confirmations |

Unobserved elevations/variance/minima are NaN; counts and provenance are zero.
Mixed ground/obstacle heights are not averaged. The maximum is a conservative measured envelope,
**not a claim about a traversable support surface**. Minimum/maximum expose ambiguity, but do not
resolve overhangs or provide vehicle clearance.
Invalid measurement variance does not create verified evidence. The variance is model-based, not
a calibrated probability/confidence.

Frame, geometry and circular-buffer indices match the raw map at acquisition processing time.
The output stamp is the original input cloud stamp, never a newly assigned publication time.
The Unity publisher stamps the completed scan with UTC time; this is a scan reference, not an exact
per-ray acquisition time. Current voxel filters discard per-point timing; no deskew is added here.
Repeated data deliberately re-stamped upstream cannot be distinguished from a new acquisition.
Clock rollback/restarted datasets require an explicit reset/restart strategy, not automatic clearing.
Duplicate high-water marks are in process memory.

The export does not use historical cells, visibility clearing or cell aging as measured ground.
It does not change fusion, raw/fused layers, standard publication settings, RA-L, MPPI or planning.

### Tests

`test_sensor_observations` checks conservative aggregation, selected variance, asymmetric XYZ,
nonzero origins/circular buffers, unknown cells, lower returns rejected by the historical fusion,
and equality of every legacy layer with export enabled/disabled.
Its paired 19,600-point/21 x 21 m benchmark alternates both modes, warms up ten times and reports
80 samples of median/p95 wall time and mean process CPU. Enabled measurements include observation
creation and GridMap serialization, but exclude DDS delivery and downstream memory.

Final local Release-build measurements (80 samples per mode):

| Export | Median wall (ms) | p95 wall (ms) | Mean process CPU (ms) |
|---|---:|---:|---:|
| Disabled | 0.346 | 0.552 | 0.368 |
| Enabled, including serialization | 0.458 | 0.696 | 0.483 |

The added median wall time was 0.112 ms and added mean CPU time 0.115 ms per acquisition
in this benchmark. These are not whole-mapper timings or a live workload capacity guarantee.
All five new mapper tests passed.

The compressed-memory package additionally runs actual installed mapper processes with export
enabled/disabled and an installed memory process in isolated domain 193. It verifies unchanged
standard published maps, exact source stamps, source exclusion, duplicate rejection, three higher
and three lower acquisitions, unknown coverage and TF translation/rotation/Z alignment.
It reports end-to-end latencies separately; these are synthetic stationary tests, not live navigation.
In the final run, median historical-output latency was 0.880 ms disabled/0.655 ms enabled and
median observation-output latency was 1.467 ms. The small sample sizes (9/9/8) and scheduling
prevent interpreting that historical-output difference as a speedup. Maxima were 982/992/992 ms,
including initial startup. The test measures publisher-to-subscriber wall time, not source-stamp
age and not downstream memory completion time.

The old `test_elevation_mapping_input_sources` currently has six pre-existing failures: three input
fixtures do not load their intended configuration, and three constructors lack
`postprocessor_num_threads`. The same six failures were reproduced using the untouched pre-phase
test executable. Its XML property name is also invalid. These unrelated legacy tests were not changed
or disabled.

Modified mapper files in this phase:
[ElevationMap.hpp](include/elevation_mapping/ElevationMap.hpp),
[ElevationMap.cpp](src/ElevationMap.cpp),
[ElevationMapping.hpp](include/elevation_mapping/ElevationMapping.hpp),
[ElevationMapping.cpp](src/ElevationMapping.cpp),
[Input.hpp](include/elevation_mapping/input_sources/Input.hpp),
[Velodyne launch](launch/elevationMappingVelodyne.launch.py),
[test_sensor_observations.cpp](test/test_sensor_observations.cpp),
[CMakeLists.txt](CMakeLists.txt), and this README.

### Changes in ROS2 version:
- `point_cloud_topic` parameter was removed
- `input_sources` parameter was introduced to specify list of input sources eg. `["top", "front"]`
- Individual input sources are specified as a parameter group. The name of the input source has to match one in the list.
- Post processing filters has to respect new config style introduced in ROS2, see grid_map [filters demo](https://github.com/ANYbotics/grid_map/blob/foxy-devel/grid_map_demos/config/filters_demo_filter_chain.yaml)
- Added cropbox filter into input processing 

Port TODO list:
- [x] Port of barebone functionality
- [ ] Fix all new bugs created during porting
- [ ] Timers
- [x] Services
- [ ] Fix multithreading
- [ ] Demos
- [ ] Testing

Known Issues:
- The current ROS2 interpretation of filter chain causes issues with parameter redeclaration when using more than 1 postprocessing thread.

Dependencies:
- [grid_map](https://github.com/ANYbotics/grid_map/tree/foxy-devel) - foxy-devel branch
    - filters - `sudo apt-get isntall ros-foxy-filters`
    - nav2_msgs
- [kindr](https://github.com/ANYbotics/kindr)
- [kindr_ros](https://github.com/SivertHavso/kindr_ros/tree/ros2) - ros2 branch

## Overview

This is a [ROS] package developed for elevation mapping with a mobile robot. The software is designed for (local) navigation tasks with robots which are equipped with a pose estimation (e.g. IMU & odometry) and a distance sensor (e.g. structured light (Kinect, RealSense), laser range sensor, stereo camera). The provided elevation map is limited around the robot and reflects the pose uncertainty that is aggregated through the motion of the robot (robot-centric mapping). This method is developed to explicitly handle drift of the robot pose estimation.

This is research code, expect that it changes often and any fitness for a particular purpose is disclaimed.

The source code is released under a [BSD 3-Clause license](LICENSE).

**Author: Péter Fankhauser<br />
Co-Author: Maximilian Wulf<br />
Affiliation: [ANYbotics](https://www.anybotics.com/)<br />
Maintainer: Maximilian Wulf, mwulf@anybotics.com, Magnus Gärtner, mgaertner@anybotics.com<br />**

This projected was initially developed at ETH Zurich (Autonomous Systems Lab & Robotic Systems Lab).

[This work is conducted as part of ANYmal Research, a community to advance legged robotics.](https://www.anymal-research.org/)

<img alt="Elevation Map Example" src="elevation_mapping_demos/doc/elevation_map.jpg" width="700">


Videos of the elevation mapping software in use:

<a alt="StarlETH Kinect elevation mapping" href="https://www.youtube.com/watch?v=I9eP8GrMyNQ"><img src="elevation_mapping_demos/doc/starleth_kinect.jpg" align="left" width="180" ></a>
<a alt="ANYmal outdoor terrain mapping" href="https://www.youtube.com/watch?v=iVMsQPTM65M"><img src="elevation_mapping_demos/doc/anymal_forrest.jpg" align="left" width="180" ></a>
<a alt="ANYmal rough-terrain locomotion planner" href="https://www.youtube.com/watch?v=CpzQu25iLa0"><img src="elevation_mapping_demos/doc/anymal_locomotion_planner.jpg" align="left" width="180" ></a>
<a alt="ANYmal outdoor stair climbing" href="https://www.youtube.com/watch?v=vSveQrJLRTo"><img src="elevation_mapping_demos/doc/anymal_outdoor_stairs.jpg" width="180" ></a>

## Citing

The robot-centric elevation mapping methods used in this software are described in the following paper (available [here](https://doi.org/10.3929/ethz-b-000272110)). If you use this work in an academic context, please cite the following publication(s):

* > P. Fankhauser, M. Bloesch, and M. Hutter,
  > **"Probabilistic Terrain Mapping for Mobile Robots with Uncertain Localization"**,
  > in IEEE Robotics and Automation Letters (RA-L), vol. 3, no. 4, pp. 3019–3026, 2018. ([PDF](http://dx.doi.org/10.1109/LRA.2018.2849506))

        @article{Fankhauser2018ProbabilisticTerrainMapping,
          author = {Fankhauser, P{\'{e}}ter and Bloesch, Michael and Hutter, Marco},
          doi = {10.1109/LRA.2018.2849506},
          title = {Probabilistic Terrain Mapping for Mobile Robots with Uncertain Localization},
          journal = {IEEE Robotics and Automation Letters (RA-L)},
          volume = {3},
          number = {4},
          pages = {3019--3026},
          year = {2018}
        }

* > P. Fankhauser, M. Bloesch, C. Gehring, M. Hutter, and R. Siegwart,
  > **"Robot-Centric Elevation Mapping with Uncertainty Estimates"**,
  > in International Conference on Climbing and Walking Robots (CLAWAR), 2014. ([PDF](http://dx.doi.org/10.3929/ethz-a-010173654))

        @inproceedings{Fankhauser2014RobotCentricElevationMapping,
          author = {Fankhauser, P\'{e}ter and Bloesch, Michael and Gehring, Christian and Hutter, Marco and Siegwart, Roland},
          title = {Robot-Centric Elevation Mapping with Uncertainty Estimates},
          booktitle = {International Conference on Climbing and Walking Robots (CLAWAR)},
          year = {2014}
        }

## Installation

### Dependencies

This software is built on the Robotic Operating System ([ROS]), which needs to be [installed](http://wiki.ros.org) first. Additionally, the Robot-Centric Elevation Mapping depends on following software:

- [Grid Map](https://github.com/anybotics/grid_map) (grid map library for mobile robots)
- [kindr](http://github.com/anybotics/kindr) (kinematics and dynamics library for robotics),
- [kindr_ros](https://github.com/anybotics/kindr_ros) (ROS wrapper for kindr),
- [Point Cloud Library (PCL)](http://pointclouds.org/) (point cloud processing),
- [Eigen](http://eigen.tuxfamily.org) (linear algebra library).


### Building

In order to install the Robot-Centric Elevation Mapping, clone the latest version from this repository into your catkin workspace and compile the package using ROS.

    cd catkin_workspace/src
    git clone https://github.com/anybotics/elevation_mapping.git
    cd ../
    catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release
    catkin build


### Unit Tests

Build tests with
    
    roscd elevation_mapping
    catkin build --catkin-make-args run_tests -- --this
   
Run the tests with
    
     rostest elevation_mapping elevation_mapping.test -t
    

## Basic Usage

In order to get the Robot-Centric Elevation Mapping to run with your robot, you will need to adapt a few parameters. It is the easiest if duplicate and adapt all the parameter files that you need to change from the `elevation_mapping_demos` package (e.g. the `simple_demo` example). These are specifically the parameter files in `config` and the launch file from the `launch` folder.

### TurtleBot3 Waffle Simulation

A running example is provided, making use of the Turtlebot3 simulation environment. This example can be used to test elevation mapping, as a starting point for further integration.

To start with, the Turtlebot3 simulation dependencies need to be installed:

    sudo apt install ros-melodic-turtlebot3*

The elevation mapping demo together with the turtlebot3 simulation can be started with

    roslaunch elevation_mapping_demos turtlesim3_waffle_demo.launch

To control the robot with a keyboard, a new terminal window needs to be opened (remember to source your ROS environment). Then run

    export TURTLEBOT3_MODEL=waffle
    roslaunch turtlebot3_teleop turtlebot3_teleop_key.launch

Velocity inputs can be sent to the robot by pressing the keys `a`, `w`,`d`, `x`. To stop the robot completely, press `s`.

### Simple Demo & Ground Truth Demo

A .ply is published as static pointcloud, elevation_mapping subscribes to it and publishes the elevation map. You can visualize it through rviz. 
For visualization, select `/elevation_mapping/elevation_map_raw`. 

**Note**. You might need to toggle the visibility of the grid_map_plugin to visualize it. 
```bash
roslaunch elevation_mapping_demos ground_truth_demo.launch
```

While ground truth demo estimates the height in map frame, simple demo sets up a more realistic deployment scenario. Here, the elevation_map is configured to track a base frame.
To get started, we suggest to play around and also visualize other published topics, such as `/elevation_mapping/elevation_map_raw` and change the height layer to another layer, e.g `elevation_inpainted`.
## Nodes

### Node: elevation_mapping

This is the main Robot-Centric Elevation Mapping node. It uses the distance sensor measurements and the pose and covariance of the robot to generate an elevation map with variance estimates.


#### Subscribed Topics

* **`/points`** ([sensor_msgs/PointCloud2])

    The distance measurements.

* **`/pose`** ([geometry_msgs/PoseWithCovarianceStamped])

    The robot pose and covariance.

* **`/tf`** ([tf2_msgs/TFMessage])

    The transformation tree.


#### Published Topics

* **`elevation_map`** ([grid_map_msgs/GridMap])

    The entire (fused) elevation map. It is published periodically (see `fused_map_publishing_rate` parameter) or after the `trigger_fusion` service is called.

* **`elevation_map_raw`** ([grid_map_msgs/GridMap])

    The entire (raw) elevation map before the fusion step.


#### Services

* **`trigger_fusion`** ([std_srvs/Empty])

    Trigger the fusing process for the entire elevation map and publish it. For example, you can trigger the map fusion step from the console with

        rosservice call /elevation_mapping/trigger_fusion

* **`get_submap`** ([grid_map_msgs/GetGridMap])

    Get a fused elevation submap for a requested position and size. For example, you can get the fused elevation submap at position (-0.5, 0.0) and size (0.5, 1.2) described in the odom frame and save it to a text file form the console with

        rosservice call -- /elevation_mapping/get_submap odom -0.5 0.0 0.5 1.2 []

* **`get_raw_submap`** ([grid_map_msgs/GetGridMap])

    Get a raw elevation submap for a requested position and size. For example, you can get the raw elevation submap at position (-0.5, 0.0) and size (0.5, 1.2) described in the odom frame and save it to a text file form the console with

        rosservice call -- /elevation_mapping/get_raw_submap odom -0.5 0.0 0.5 1.2 []

* **`clear_map`** ([std_srvs/Empty])

    Initiates clearing of the entire map for resetting purposes. Trigger the map clearing with

        rosservice call /elevation_mapping/clear_map

* **`masked_replace`** ([grid_map_msgs/SetGridMap])

    Allows for setting the individual layers of the elevation map through a service call. The layer mask can be used to only set certain cells and not the entire map. Cells containing NAN in the mask are not set, all the others are set. If the layer mask is not supplied, the entire map will be set in the intersection of both maps. The provided map can be of different size and position than the map that will be altered. An example service call to set some cells marked with a mask in the elevation layer to 0.5 is

        rosservice call /elevation_mapping/masked_replace "map:
          info:
            header:
              seq: 3
              stamp: {secs: 3, nsecs: 80000000}
              frame_id: 'odom'
            resolution: 0.1
            length_x: 0.3
            length_y: 0.3
            pose:
              position: {x: 5.0, y: 0.0, z: 0.0}
              orientation: {x: 0.0, y: 0.0, z: 0.0, w: 0.0}
          layers: [elevation,mask]
          basic_layers: [elevation]
          data:
          - layout:
              dim:
              - {label: 'column_index', size: 3, stride: 9}
              - {label: 'row_index', size: 3, stride: 3}
              data_offset: 0
            data: [0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5]
          - layout:
              dim:
              - {label: 'column_index', size: 3, stride: 9}
              - {label: 'row_index', size: 3, stride: 3}
              data_offset: 0
            data: [0, 0, 0, .NAN, .NAN, .NAN, 0, 0, 0]
          outer_start_index: 0
          inner_start_index: 0"

* **`save_map`** ([grid_map_msgs/ProcessFile])

    Saves the current fused grid map and raw grid map to rosbag files. Field `topic_name` must be a base name, i.e. no leading slash character (/). If field `topic_name` is empty, then `elevation_map` is used per default. Example with default topic name

        rosservice call /elevation_mapping/save_map "file_path: '/home/integration/elevation_map.bag' topic_name: ''"

* **`load_map`** ([grid_map_msgs/ProcessFile])

    Loads the fused grid map and raw grid map from rosbag files. Field `topic_name` must be a base name, i.e. no leading slash character (/). If field `topic_name` is empty, then `elevation_map` is used per default. Example with default topic name

        rosservice call /elevation_mapping/load_map "file_path: '/home/integration/elevation_map.bag' topic_name: ''"

* **`disable_updates`** ([std_srvs/Empty])

    Stops updating the elevation map with sensor input. Trigger the update stopping with

        rosservice call /elevation_mapping/disable_updates {}

* **`enable_updates`** ([std_srvs/Empty])

    Start updating the elevation map with sensor input. Trigger the update starting with

        rosservice call /elevation_mapping/enable_updates {}

#### Parameters

* **`DEPRECATED point_cloud_topic`** (string, default: "/points")

    The name of the distance measurements topic. Use input_sources instead. 
    
* **`input_sources`** (list of input sources, default: none)

    Here you specify your inputs to elevation mapping, currently "pointcloud" inputs are supported. 
    
    Example configuration:
    ```yaml
    input_sources:
        front: # A name to identify the input source
          type: pointcloud # Supported types: pointcloud
          topic: /lidar_front/depth/points
          queue_size: 1
          publish_on_update: true # Wheter to publish the elevation map after a callback from this source. 
        rear:
          type: pointcloud
          topic: /lidar_rear/depth/points
          queue_size: 5
          publish_on_update: false
    ```
    No input sources can be configured with an empty array:
    ```yaml
    input_sources: []
    ```
* **`robot_pose_topic`** (string, default: "/robot_state/pose")

    The name of the robot pose and covariance topic.

* **`base_frame_id`** (string, default: "/robot")

    The id of the robot base tf frame.

* **`map_frame_id`** (string, default: "/map")

    The id of the tf frame of the elevation map.

* **`track_point_frame_id`** (string, default: "/robot")

    The elevation map is moved along with the robot following a *track point*. This is the id of the tf frame in which the track point is defined.

* **`track_point_x`**, **`track_point_y`**, **`track_point_z`** (double, default: 0.0, 0.0, 0.0)

    The elevation map is moved along with the robot following a *track point*. This is the position of the track point in the `track_point_frame_id`.

* **`robot_pose_cache_size`** (int, default: 200, min: 0)

    The size of the robot pose cache.

* **`min_update_rate`** (double, default: 2.0)

    The mininum update rate (in Hz) at which the elevation map is updated either from new measurements or the robot pose estimates.

* **`fused_map_publishing_rate`** (double, default: 1.0)

    The rate for publishing the entire (fused) elevation map.

* **`relocate_rate`** (double, default: 3.0)

    The rate (in Hz) at which the elevation map is checked for relocation following the tracking point.

* **`length_in_x`**, **`length_in_y`** (double, default: 1.5, min: 0.0)

    The size (in m) of the elevation map.

* **`position_x`**, **`position_y`** (double, default: 0.0)

    The position of the elevation map center, in the elevation map frame. This parameter sets the planar position offsets between the generated elevation map and the frame in which it is published (`map_frame_id`). It is only useful if no `track_point_frame_id` parameter is used.

* **`resolution`** (double, default: 0.01, min: 0.0)

    The resolution (cell size in m/cell) of the elevation map.

* **`min_variance`**, **`max_variance`** (double, default: 9.0e-6, 0.01)

    The minimum and maximum values for the elevation map variance data.

* **`mahalanobis_distance_threshold`** (double, default: 2.5)

    Each cell in the elevation map has an uncertainty for its height value. Depending on the Mahalonobis distance of the existing height distribution and the new measurements, the incoming data is fused with the existing estimate, overwritten, or ignored. This parameter determines the threshold on the Mahalanobis distance which determines how the incoming measurements are processed.

* **`sensor_processor/ignore_points_above`** (double, default: inf)
    A hard threshold on the height of points introduced by the depth sensor. Points with a height over this threshold will not be considered valid during the data collection step.

* **`sensor_processor/ignore_points_below`** (double, default: -inf)
    A hard threshold on the height of points introduced by the depth sensor. Points with a height below this threshold will not be considered valid during the data collection step.

* **`multi_height_noise`** (double, default: 9.0e-7)

    Noise added to measurements that are higher than the current elevation map at that particular position. This noise-adding process is only performed if a point falls over the Mahalanobis distance threshold. A higher value is useful to adapt faster to dynamic environments (e.g., moving objects), but might cause more noise in the height estimation.

* **`min_horizontal_variance`**, **`max_horizontal_variance`** (double, default: pow(resolution / 2.0, 2), 0.5)

    The minimum and maximum values for the elevation map horizontal variance data.

* **`enable_visibility_cleanup`** (bool, default: true)

    Enable/disable a separate thread that removes elements from the map which are not visible anymore, by means of ray-tracing, originating from the sensor frame.

* **`visibility_cleanup_rate`** (double, default: 1.0)

    The rate (in Hz) at which the visibility clean-up is performed.

* **`enable_continuous_cleanup`** (bool, default: false)

    Enable/disable a continuous clean-up of the elevation map. If enabled, on arrival of each new sensor data the elevation map will be cleared and filled up only with the latest data from the sensor. When continuous clean-up is enabled, visibility clean-up will automatically be disabled since it is not needed in this case.
    
* **`num_callback_threads`** (int, default: 1, min: 1)
    The number of threads to use for processing callbacks. More threads results in higher throughput, at cost of more resource usage. 

* **`postprocessor_pipeline_name`** (string, default: postprocessor_pipeline)

    The name of the pipeline to execute for postprocessing. It expects a pipeline configuration to be loaded in the private namespace of the node under this name. 
    E.g.:
    ```
      <node pkg="elevation_mapping" type="elevation_mapping" name="elevation_mapping" output="screen">
          ...
          <rosparam command="load" file="$(find elevation_mapping_demos)/config/postprocessor_pipeline.yaml" />
      </node>
    ```
    A pipeline is a grid_map_filter chain, see grid_map_demos/filters_demo.yaml and [ros / filters](http://wiki.ros.org/filters) for more information. 

* **`postprocessor_num_threads`** (int, default: 1, min: 1)

    The number of threads to use for asynchronous postprocessing. More threads results in higher throughput, at cost of more resource usage. 

* **`scanning_duration`** (double, default: 1.0)

    The sensor's scanning duration (in s) which is used for the visibility cleanup. Set this roughly to the duration it takes between two consecutive full scans (e.g. 0.033 for a ToF camera with 30 Hz, or 3 s for a rotating laser scanner). Depending on how dense or sparse your scans are, increase or reduce the scanning duration. Smaller values lead to faster dynamic object removal and bigger values help to reduce faulty map cleanups.

* **`sensor_cutoff_min_depth`**, **`sensor_cutoff_max_depth`** (double, default: 0.2, 2.0)

    The minimum and maximum values for the length of the distance sensor measurements. Measurements outside this interval are ignored.

* **`sensor_model_normal_factor_a`**, **`sensor_model_normal_factor_b`**, **`sensor_model_normal_factor_c`**, **`sensor_model_lateral_factor`** (double)

    The data for the sensor noise model.

## Changelog

See [Changelog]

## Bugs & Feature Requests

Please report bugs and request features using the [Issue Tracker](https://github.com/anybotics/elevation_mapping/issues).

[Changelog]: CHANGELOG.rst
[ROS]: http://www.ros.org
[rviz]: http://wiki.ros.org/rviz
[grid_map_msgs/GridMap]: https://github.com/anybotics/grid_map/blob/master/grid_map_msgs/msg/GridMap.msg
[sensor_msgs/PointCloud2]: http://docs.ros.org/api/sensor_msgs/html/msg/PointCloud2.html
[geometry_msgs/PoseWithCovarianceStamped]: http://docs.ros.org/api/geometry_msgs/html/msg/PoseWithCovarianceStamped.html
[tf2_msgs/TFMessage]: http://docs.ros.org/en/noetic/api/tf2_msgs/html/msg/TFMessage.html
[std_srvs/Empty]: http://docs.ros.org/api/std_srvs/html/srv/Empty.html
[grid_map_msgs/GetGridMap]: https://github.com/anybotics/grid_map/blob/master/grid_map_msgs/srv/GetGridMap.srv
[grid_map_msgs/ProcessFile]: https://github.com/ANYbotics/grid_map/blob/master/grid_map_msgs/srv/ProcessFile.srv