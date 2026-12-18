# Online ROS adapters

Both adapters use [the same node](node.cpp) and link the C++ library at the repository root. Keep the full repository together and build the adapter for your ROS distribution.

Enable the full registered LiDAR cloud on your odometry node. Publish one scan per pose with matching timestamps. Use ROS remapping if the upstream topic names differ.

## ROS 2 Jazzy

Run from the repository root. Install the [core dependencies](../README.md#build-and-test), Cyclone DDS and the packages listed in [package.xml](ros2/package.xml). Use the same DDS implementation and domain on the odometry and BEV-Scene processes. On the tested WSL2 host, Cyclone DDS delivered both streams. The default Fast DDS configuration discovered endpoints but failed to deliver the test sequence.

```bash
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
colcon build --base-paths ros/ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 run bev_scene_ros2 bev_node
```

For LiDAR-only odometry publishing registered XYZI scans on `/cloud_registered`, run the following command.

```bash
ros2 run bev_scene_ros2 bev_node --ros-args -p use_color:=false -r /cloud_lio:=/cloud_registered
```

For a local integration test, stop your live node first. Choose an unused domain. The test starts its own nodes and publishes synthetic odometry and clouds. It checks the corrected path, loop event and trajectory file.

```bash
ROS_DOMAIN_ID=43 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 tests/ros2_replay.py
```

## ROS 1 Noetic

The ROS 1 adapter has not been tested on Noetic. Build from the full repository in a catkin workspace, with the ROS 2 package excluded. Start roscore in another terminal.

```bash
source /opt/ros/noetic/setup.bash
catkin_make -DCATKIN_WHITELIST_PACKAGES=bev_scene_ros1 -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
rosrun bev_scene_ros1 bev_node
```

For LiDAR-only scans on `/cloud_registered`, run the following command.

```bash
rosrun bev_scene_ros1 bev_node _use_color:=false /cloud_lio:=/cloud_registered
```

## Topics

| Direction | Topic | Type | Contents |
|---|---|---|---|
| In | /aft_mapped_to_init | nav_msgs/Odometry | World from body, metres, xyzw |
| In | /cloud_lio | sensor_msgs/PointCloud2 | World XYZ + intensity, float32 |
| In | /cloud_registered | sensor_msgs/PointCloud2 | World XYZ + packed rgb, float32, optional with use_color=false |
| Out | /bev_scene/path | nav_msgs/Path | Corrected keyframes in map |
| Out | /bev_scene/loop | std_msgs/Float64MultiArray | One event per accepted loop |

### Loop event fields

```text
query_id match_id t_query_s t_match_s score inlier_ratio inlier_rmse_m correction_m correction_deg
```

All required headers must have **identical timestamps** and the configured world_frame (default camera_init). No TF conversion or pose interpolation is performed. The node retains up to 32 incomplete timestamps and discards older frames once a newer complete frame is processed. Use the standard ROS remapping syntax for other topic names. Set `--ros-args -p best_effort:=true` for ROS 2 best-effort sensor publishers. The default is reliable.

## Parameters

| Name | Default | Meaning |
|---|---|---|
| fusion_mode | 3 with RGB, 1 otherwise | 3 bidirectional logit, 2 amplify-only, 1 LiDAR, 0 legacy |
| use_color | true | Wait for RGB |
| world_frame | camera_init | Required input frame |
| keyframe_interval | 10 | Input frames per keyframe |
| accumulate_frames | 5 | Scans per descriptor |
| output_dir | bev_results/&lt;run-id&gt; | New directory relative to process working directory |
| best_effort | false | ROS 2 input QoS only |

Start the subscriber before replay. Allow the final path update before shutting down. Ctrl+C drains pending backend jobs and saves files. Events processed during shutdown are available in loops.csv. The node does not broadcast TF.

After shutdown, [rebuild a global map](../README.md#rebuild-a-map) from the saved output directory.
