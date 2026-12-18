# BEV-Scene

**BEV-Scene: Reliability-Aware Polar BEV Loop Closure Measurement for LiDAR-Inertial-Visual Odometry**<br>
*Measurement* · Accepted 18 December 2026

[Supported systems](#supported-systems) · [ROS quick start](ros/README.md) · [C++ example](apps/bev_run.cpp) · [Rebuild a map](#rebuild-a-map) · [Paper results](#results)

BEV-Scene checks whether a LiDAR–inertial–visual odometry system has returned to a previously mapped place. It tests a candidate in bird’s-eye view (BEV) before spending time on 3D registration. The pipeline requires no trained model.

![Campus map without loop closure on the left and with BEV-Scene on the right](docs/figures/loop_closure_comparison.png)

*Campus sequence.* Compare the three enlarged regions. Drift splits walls into parallel traces on the left. Loop constraints bring the repeated observations into alignment on the right.

**Score validation.** The default multimodal path uses the [bidirectional logit gate](src/loop_detection.cpp). We compared C++ and Python scores for 2,191 archived pairs across eight multimodal sequences using the same visibility masks. The maximum absolute difference was 2.22 × 10⁻¹⁶. The figures and benchmarks below come from the paper. This check starts at the alignment curves and excludes point-cloud processing and full benchmark replay.

## Supported systems

| Environment | How to run | Verification |
|---|---|---|
| Ubuntu 24.04 on WSL2 | [C++17 library and PCD runner](#build-and-test) | Gate and offline replay tests passed with PCL 1.14, OpenCV 4.6 and Ceres 2.2. |
| ROS 2 Jazzy on Ubuntu 24.04 under WSL2 | [ROS 2 node](ros/README.md#ros-2-jazzy) | RGB and LiDAR-only synthetic replay passed with Cyclone DDS. |
| ROS 1 Noetic | [Catkin adapter](ros/README.md#ros-1-noetic) | Source provided. Build and runtime verification are pending. |

Windows users can run the tested Ubuntu setup through WSL2. Native Windows, macOS and other Linux environments have not been validated.

### Connecting an odometry system

- **ROS topics** · Check the [input topics](ros/README.md#topics) and enable the full registered LiDAR cloud. The online tests use synthetic messages.
- **FAST-LIO, FAST-LIVO2, Point-LIO and other front ends** · Integration requires compatible messages or a [C++ adapter](apps/bev_run.cpp). These systems have not been tested individually. Supply body poses and world-frame XYZI scans. Optional colored scans must use packed RGB. For ROS, match timestamps and frame IDs exactly. Remapping alone cannot transform sensor-local points.

The library can also run without ROS. See [offline replay](#replay-a-sequence) for the input format.

### Scoring modes

Multimodal input defaults to mode 3. Set `fusion_mode` in ROS or `LoopClosureConfig::fusion_mode` in C++. Disabling color in ROS selects mode 1 by default. A dash in the offline manifest omits the color cloud for that frame while mode 3 still evaluates structure.

| Mode | Score |
|---|---|
| **3** | **Bidirectional logit gate** with corroboration and contradiction at a shared yaw |
| 2 | Amplify-only baseline with separate color and height gains |
| 1 | Raw LiDAR retrieval similarity |
| 0 | Legacy sharpness gain |

Defaults are 60 yaw samples, chrominance gain 4, headroom ratio 0.35, positive and negative evidence gains 5 and 10, and proposal threshold 0.60.

## How the paper measures a loop

![Paper pipeline from scan accumulation to pose graph optimization](docs/figures/system_architecture.png)

1. **Retrieve nearby places.** Accumulate five scans and partition the BEV into 16 logarithmic rings with more sectors at longer ranges. Each ring contributes eight values to a rotation-invariant 128-dimensional index (0.50 KiB per keyframe).
2. **Check the heading.** Keep a separate 608-cell map for verification. Shift sectors through 60 candidate yaw angles and compare the structural and opponent-color responses. A joint peak supports a consistent alignment.
3. **Decide whether to register.** The paper’s gate accounts for visible overlap and conflicting evidence. GICP estimates the relative pose for the selected candidate. Ceres then optimizes the trajectory using accepted loop constraints.

![Basement1 keyframe 12, from accumulated points through polar cells to ring signatures](docs/figures/feature_extraction_pipeline.png)

*Basement1, keyframe 12.* Ring aggregation keeps the retrieval index small. The separate sector map preserves the angular detail needed to check a match.

<details>
<summary>Inspect two accepted revisits and one rejected look-alike</summary>

![Accepted and rejected matches with corresponding trajectory proposals](docs/figures/loop_matching_comparison.png)

Rows 1 and 2 show true revisits. Row 3 shows a different place with similar geometry. In the trajectories below, green marks true proposals and red marks false proposals before GICP.

![Alignment responses and true proposals at a fixed false-proposal budget](docs/figures/gate_mechanism_only.png)

</details>

<a id="results"></a>

## Paper results

Protocol I compares six baselines under a shared local search policy. The 11 sequences cover 26.8 km. Each sequence has equal weight.

| Method | Coverage | mAP | R@1 | Public mAP | Public R@1 |
|---|---:|---:|---:|---:|---:|
| **BEV-Scene** | **11/11** | **0.899** | **0.706** | **0.873** | **0.687** |
| BEVPlace++ | 11/11 | 0.784 | 0.206 | 0.835 | 0.226 |
| iBTC | 9/11 | 0.760 | 0.312 | 0.806 | 0.360 |
| MinkLoc++ | 11/11 | 0.656 | 0.089 | 0.669 | 0.114 |
| NetVLAD | 11/11 | 0.575 | 0.100 | 0.551 | 0.102 |
| Scan Context++ | 11/11 | 0.520 | 0.092 | 0.467 | 0.106 |
| STD | 10/11 | 0.443 | 0.116 | 0.392 | 0.139 |

The public subset contains eight sequences. iBTC covered six and STD covered seven. The other methods covered all eight.

![Precision–recall curves for 11 sequences and their mean](docs/figures/combined_pr_curves_all.png)

### Online registration workload

With the same odometry, GICP and Ceres back end across all three methods, the proposed gate reduced GICP calls by **30.7%** versus LiDAR-only and **54.3%** versus amplify-only. It also passed fewer true edges to the graph. The counts below show both sides of that trade-off.

| Scorer | GICP calls | True graph edges | False graph edges |
|---|---:|---:|---:|
| LiDAR-only | 2,022 | 306 | 9 |
| Amplify-Only | 3,067 | 356 | 18 |
| **BEV-Scene** | **1,402** | 295 | **7** |

The paper reports **0.271 ms per candidate** for ring-shift alignment and gating on an Intel Core i7-11700K. Descriptor generation, GICP and graph optimization are separate costs.

## Build and test

Tested on Ubuntu 24.04 under WSL2 with PCL 1.14, OpenCV 4.6 and Ceres 2.2.

```sh
sudo apt install build-essential cmake libpcl-dev libopencv-dev libceres-dev python3
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
ctest --test-dir build -V
```

The replay test generates binary PCDs in a temporary directory. It checks a 31-keyframe sequence with an 8 cm offset on revisit, the recovered translation, reduced endpoint error, a single LiDAR-only frame and protection of existing outputs. It reuses a synthetic scan to isolate the back end. It does not measure dataset accuracy.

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

Choose a fresh output directory for each run. Failed runs can leave partial files. The two CSV files are whitespace-delimited with commented headers.

| Output | Content |
|---|---|
| keyframes.csv | Raw and corrected keyframe poses |
| loops.csv | Accepted pairs, score, inlier ratio, RMSE and correction |
| trajectory_corrected.txt | Per-frame TUM trajectory, t tx ty tz qx qy qz qw |
| keyframes/ | Compressed submaps in each keyframe body frame |

## Rebuild a map

After the offline runner exits or the ROS node shuts down cleanly, use the run directory containing `keyframes.csv` and `keyframes/`. For ROS, use the output path printed at startup. The [script](scripts/rebuild_map.sh) builds the [PCD exporter](apps/export_map.cpp) on demand using the [build dependencies](#build-and-test). Run it from the repository root.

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

The exporter transforms each body-frame submap into the selected world frame, then averages points per voxel. The default voxel size is 0.05 m. Pass 0 to retain all points in memory. RGB export skips frames missing color and requires at least one colored submap. A trajectory alone cannot reconstruct the map.

The optional fifth argument selects a new output path. Existing files are protected. To compare drift in CloudCompare, load the two geometry maps with the same coordinate shift.

```bash
bash scripts/rebuild_map.sh results/run01 geo corrected 0.02 results/fine.pcd
```

## Integration and scoring

Link the CMake target `bev_scene`. See [the runner](apps/bev_run.cpp) for a complete caller. Feed `loop::LoopClosureModule::processColorFrame` from one producer, then call `stop()` to drain the worker before reading final results. The module copies each input. Allow memory for queued scans and disk space for submaps.

- [Detection settings](include/bev_scene/types.h) default to 0.2 m cells, a 200-cell grid, five accumulated frames and one keyframe every ten frames.
- [Candidate selection](src/loop_closure.cpp) starts at ten keyframes. It considers up to five nearby eligible poses within 10 m, subject to temporal, path and excursion gates. Short sequences can legitimately yield no loops.
- [Scoring](src/loop_detection.cpp) selects the largest gated score before GICP. See [the regression test](tests/gate.cpp) for a case where contradictory evidence reverses the LiDAR ranking.
- [Verification and optimization settings](include/bev_scene/loop_closure.h) control GICP, gravity checks and graph consistency. The CLI uses library defaults. Sequence-specific paper configurations and benchmark datasets are not bundled.

## License

BEV-Scene is licensed under the [PolyForm Noncommercial License 1.0.0](LICENSE). Third-party materials retain their original terms. Paper figures are excluded.
