# BEV-Scene

## Paper

The paper is currently in production at *Measurement*.

![Trajectories and loop closures for NCLT, Campus and Basement1](docs/figures/loop-closures.gif)

[View animation](https://raw.githubusercontent.com/elon876/BEV-Scene/main/docs/figures/loop-closures.gif) · [Gallery](#gallery) · [ROS setup](ros/README.md) · [Build](#build-and-test) · [Replay](#replay-a-sequence) · [Rebuild a map](#rebuild-a-map) · [C++](apps/bev_run.cpp)

Training-free loop closure for LiDAR–inertial–visual odometry. BEV-Scene compares bird’s-eye views of a place, checks the alignment in 3D and uses accepted revisits to correct the trajectory and rebuild the map.

Pink links connect revisits on the map. A ring highlights each new match, and the arcs below each route connect the two visits along the progress bar. The white dot marks the start and the amber dot tracks the current pose.

The animation follows the optimized paths and true loop links from the paper’s trajectory figure. Playback is normalized by distance along each path.

## Gallery

### Campus before and after loop closure

![Campus map before loop closure on the left and after optimization on the right](docs/figures/loop_closure_comparison.png)

Look at the three enlarged regions. On the left, drift makes the same wall appear twice. On the right, the two passes line up after loop closure. [Rebuild both maps from a run](#rebuild-a-map).

### Recognizing a revisit

![Query and candidate views, polar sector correspondences and alignment overlays](docs/figures/matches.png)

Read each row from left to right. The first two columns show the current scan and a candidate. The colored lines connect matching sectors. In the final column, the red overlay aligns with the earlier scan in the first two rows. The third pair has a similar layout, but the walls cross after alignment, so the match is rejected.

### From outdoor routes to indoor corridors

![NCLT imagery and point-cloud maps from outdoor routes, a basement and a campus](docs/figures/scenes.jpg)

The top row shows NCLT and MARS-LVIG scenes. The middle row shows FAST-LIVO2 scans. The bottom row follows the paths through Basement1 and Campus.

### Inside a keyframe

![Basement1 keyframe 12, from accumulated scans to a polar grid and ring signatures](docs/figures/feature_extraction_pipeline.png)

Each ring summarizes geometry and color for retrieval. The sector map keeps the angular detail needed to rotate a candidate into alignment.

## Run BEV-Scene

| Starting point | Entry point | Output |
|---|---|---|
| Live odometry and registered clouds | [ROS 2](ros/README.md#ros-2-jazzy) or [ROS 1](ros/README.md#ros-1-noetic) | Corrected path and loop events |
| Saved poses and PCD scans | [Offline replay](#replay-a-sequence) | Keyframes, loop pairs and a TUM trajectory |
| A completed run | [Map reconstruction](#rebuild-a-map) | Intensity or RGB maps with original or optimized poses |
| An existing C++ front end | [C++ example](apps/bev_run.cpp) | In-process access to poses, loops and submaps |

## Supported systems

| Environment | How to run | Details |
|---|---|---|
| Ubuntu 24.04 on WSL2 | [C++17 library and PCD runner](#build-and-test) | Gate and offline replay tests passed with PCL 1.14, OpenCV 4.6 and Ceres 2.2. |
| ROS 2 Jazzy on Ubuntu 24.04 under WSL2 | [ROS 2 node](ros/README.md#ros-2-jazzy) | RGB and LiDAR-only synthetic replay passed with Cyclone DDS. |
| ROS 1 Noetic | [Catkin adapter](ros/README.md#ros-1-noetic) | Catkin source package. |

### Connecting an odometry system

- **ROS topics** · Check the [input topics](ros/README.md#topics) and enable the full registered LiDAR cloud.
- **FAST-LIO, FAST-LIVO2, Point-LIO and other front ends** · Integration requires compatible messages or a [C++ adapter](apps/bev_run.cpp). Supply body poses and world-frame XYZI scans. Optional colored scans must use packed RGB. For ROS, match timestamps and frame IDs exactly. Transform sensor-local points into the world frame before publishing.

The library can also run without ROS. See [offline replay](#replay-a-sequence) for the input format.

## Build and test

Tested on Ubuntu 24.04 under WSL2 with PCL 1.14, OpenCV 4.6 and Ceres 2.2.

```sh
sudo apt install build-essential cmake libpcl-dev libopencv-dev libceres-dev python3
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
ctest --test-dir build -V
```

The replay test generates synthetic binary PCDs in a temporary directory. It checks a 31-keyframe sequence with an 8 cm offset on revisit, the recovered translation, reduced endpoint error, a single LiDAR-only frame and protection of existing outputs. A second test checks all 105 frames across 11 keyframes, including missing RGB scans and a partial final submap.

## Replay a sequence

```sh
./build/bev_run data/frames.txt results/run01
```

Each non-comment line contains ten whitespace-separated fields. Use strictly increasing timestamps in seconds, translations in metres and a quaternion in **xyzw** order. The pose maps body coordinates into the odometry world. Both clouds must already be in that same world frame. Transform sensor-local scans upstream using extrinsics and the frame pose. The CLI assumes gravity along negative Z.

```text
# t tx ty tz qx qy qz qw lidar_pcd color_pcd
0.00 0 0 0 0 0 0 1 scans/000.pcd colors/000.pcd
0.10 0.1 0 0 0 0 0 1 scans/001.pcd -
```

PCD paths are relative to the manifest and cannot contain whitespace. Use float32 fields x y z intensity for LiDAR and x y z rgb (packed PCL RGB) for color. A dash omits the color cloud. Supply finite points. Append `--keyframes` for one keyframe per row and no multi-frame accumulation. The 30-frame separation and 200-frame cooldown then count input keyframes.

Choose a fresh output directory for each run. Failed runs can leave partial files. The CSV files are whitespace-delimited with commented headers.

| Output | Content |
|---|---|
| frames.csv | Frame boundaries, timestamps, original poses and LiDAR/RGB point counts |
| keyframes.csv | Raw and corrected keyframe poses |
| loops.csv | Accepted pairs, score, inlier ratio, RMSE and correction |
| trajectory_corrected.txt | Per-frame TUM trajectory, t tx ty tz qx qy qz qw |
| keyframes/ | Compressed submaps in each keyframe body frame |

## Rebuild a map

After offline replay or a clean ROS shutdown, keep `frames.csv`, `trajectory_corrected.txt`, `keyframes.csv` and `keyframes/` together. For ROS, use the output path printed at startup. The [script](scripts/rebuild_map.sh) builds the [PCD exporter](apps/export_map.cpp) on demand using the [build dependencies](#build-and-test). Run it from the repository root.

```bash
bash scripts/rebuild_map.sh results/run01
bash scripts/rebuild_map.sh results/run01 rgb corrected 0.05
bash scripts/rebuild_map.sh results/run01 geo odom 0.05
```

| Output in the run directory | Points | Poses |
|---|---|---|
| `map_geo_corrected.pcd` | LiDAR with intensity | Optimized |
| `map_rgb_corrected.pcd` | Colored points | Optimized |
| `map_geo_odom.pcd` | LiDAR with intensity | Original odometry |

**Full-frame reconstruction is the default.** Each compressed submap stores consecutive scans in acquisition order. The exporter uses the point counts in `frames.csv` to recover each scan, then applies the matching pose from `trajectory_corrected.txt` before voxel averaging. Intermediate poses interpolate the neighboring keyframe corrections. The C++ map preview uses the same per-frame corrections.

Use `keyframe` instead of `corrected` to apply a single rigid correction per submap. Older runs without `frames.csv` use that mode automatically with a warning. Replay the original scans to generate the frame index for those runs.

The default voxel size is 0.05 m. Pass 0 to retain all points in memory. RGB export skips frames missing color and requires at least one colored submap.

The optional fifth argument selects a new output path. Existing files are protected. To compare drift in CloudCompare, load the two geometry maps with the same coordinate shift.

```bash
bash scripts/rebuild_map.sh results/run01 geo corrected 0.02 results/fine.pcd
```

## How it works

![Processing pipeline from scan accumulation to pose graph optimization](docs/figures/system_architecture.png)

1. **Retrieve candidates.** Combine recent scans in a polar grid and compare ring signatures with nearby historical keyframes.
2. **Check the heading.** Shift sectors around each ring. The bidirectional gate rewards geometry and color that agree on a heading and reduces confidence when they conflict.
3. **Correct the map.** GICP estimates the relative pose. Ceres optimizes the trajectory using accepted constraints, then the map exporter places each scan at its corrected pose.

### Scoring modes

Multimodal input defaults to mode 3. Set `fusion_mode` in ROS or `LoopClosureConfig::fusion_mode` in C++. Disabling color in ROS selects mode 1 by default. A dash in the offline manifest omits the color cloud for that frame while mode 3 still evaluates structure.

| Mode | Score |
|---|---|
| **3** | **Bidirectional logit gate** with corroboration and contradiction at a shared yaw |
| 2 | Amplify-only baseline with separate color and height gains |
| 1 | Raw LiDAR retrieval similarity |
| 0 | Legacy sharpness gain |

Defaults are 60 yaw samples, chrominance gain 4, headroom ratio 0.35, positive and negative evidence gains 5 and 10, and proposal threshold 0.60.

## Integration and scoring

Link the CMake target `bev_scene`. See [the runner](apps/bev_run.cpp) for a complete caller. Feed `loop::LoopClosureModule::processColorFrame` from one producer, then call `stop()` to drain the worker before reading final results. The module copies each input. Allow memory for queued scans and disk space for submaps.

- [Detection settings](include/bev_scene/types.h) default to 0.2 m cells, a 200-cell grid, five accumulated frames and one keyframe every ten frames.
- [Candidate selection](src/loop_closure.cpp) starts at ten keyframes. It considers up to five nearby eligible poses within 10 m, subject to temporal, path and excursion gates. Short sequences can legitimately yield no loops.
- [Scoring](src/loop_detection.cpp) selects the largest gated score before GICP. See [the regression test](tests/gate.cpp) for a case where contradictory evidence reverses the LiDAR ranking.
- [Verification and optimization settings](include/bev_scene/loop_closure.h) control GICP, gravity checks and graph consistency. The CLI uses library defaults.

## License

BEV-Scene is licensed under the [PolyForm Noncommercial License 1.0.0](LICENSE). Third-party materials retain their original terms. Paper figures are excluded.
