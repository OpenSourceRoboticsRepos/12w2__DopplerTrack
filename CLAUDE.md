# CLAUDE.md

## What this is

DopplerTrack (IROS 2025, "Simpler Is Better: Revisiting Doppler Velocity for Enhanced Moving
Object Tracking with FMCW LiDAR"). A learning-free multi-object tracker for FMCW LiDAR that
uses the per-point Doppler (radial) velocity:

1. reconstruct each point's velocity along the ego axis (`Vr / cos(az) / cos(el)`), bucket it and
   take the dominant far-range bucket as the static scene -> static/dynamic split in O(N);
2. cluster the dynamic points (CVC curved-voxel clustering), fit min-area rectangles, NMS;
3. track with Hungarian assignment over velocity-direction hypotheses ("searchers"), classify
   boxes with per-class size priors, and write per-frame SUSTechPOINTS JSON.

ROS 1 Noetic catkin package `dopplertrack`, C++ (PCL 1.10, OpenCV 4.2, nlohmann-json),
plus a Python evaluation (`eval/`) built on a modified py-motmetrics with point-based IoU.

## Build

```bash
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src && git clone https://github.com/12w2/DopplerTrack.git
cd .. && catkin_make && source devel/setup.bash
```
Needs `ros-noetic-pcl-ros`, `ros-noetic-pcl-conversions`, `libopencv-dev`, `nlohmann-json3-dev`.

## Run

```bash
roslaunch dopplertrack dopplertarck_<straight|intersection|aq_car|aeva_car>.launch
cd eval && python eval.py <Straight|Intersection|Aq-car|Aeva-car>
```
Data must be placed in `data/` (`original_bin/<seq>/*.bin`, `dynamic_pcd/<seq>/NNN.pcd`);
it is only distributed on request via a Google Form (not in the repo).

## Architecture

- `src/publisher_node.cpp` reads `.bin` frames (`aq`: 6 float32 x,y,z,intensity,velocity,time;
  `aeva`: HeLiPR Aeva format with angle correction/ROI filter) and publishes `/fmcw_pc` at 10 Hz.
- `src/detector_node.cpp` (+ `src/detecting/CVC_cluster.cpp`, `include/detecting/backgroundSubtraction.h`
  used for roadside sensors when `use_car_flag=false`) publishes `DetectedObjectArray` on
  `/merge_detected_objects1`.
- `src/tracker_node.cpp` (+ `include/hungarian/`) tracks, classifies, writes
  `<output_dir>/NNNNNN.json` (frame counter from 1). Objects appear after 3 consecutive matches.
- `eval/eval.py` converts JSON to MOT15 rows and computes MOTA/MOTP etc. with point-count IoU
  (`eval/motmetrics/distances.py`, reads `../data/dynamic_pcd/<seq>/{frame:03}.pcd`).
  Dataset names and frame windows are hard-coded in `dataset_configs`.
- `launch/*.launch` hold the per-dataset hyper-parameters (ground height, `use_car_flag`).

## Docker (replication)

- `Dockerfile` (root): `ros:noetic-perception-focal`, nlohmann-json, pinned eval deps
  (pip upgraded for open3d wheels; open3d installed `--no-deps` to keep ROS's PyYAML), catkin build.
- `docker/run_demo.sh` (default CMD): generates a synthetic sequence with
  `docker/gen_synthetic.py` (ray-cast road scene, ego 5 m/s, 4 moving objects, Doppler per point,
  plus GT and dynamic PCDs), runs `docker/demo_synthetic.launch` (Aq-car parameters) on a ROS
  master at port 11384, then the repo's `eval.py` via `docker/eval_synthetic.py` (registers the
  dataset, limits the IoU process pool) and prints `[demo] RESULT: PASS|FAIL` (MOTA >= 0.3).

```bash
docker build --progress=plain -t osrr/12w2__dopplertrack:demo .
docker run --rm --name osrr_dopplertrack osrr/12w2__dopplertrack:demo
```
CPU only; no GPU needed.
