---
venue: IROS
year: 2025
repo: 12w2__DopplerTrack
url: https://github.com/12w2/DopplerTrack
commit: 780d0e4
paper: "Simpler Is Better: Revisiting Doppler Velocity for Enhanced Moving Object Tracking with FMCW LiDAR"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/gen_synthetic.py, docker/demo_synthetic.launch, docker/eval_synthetic.py
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: synthetic (ray-cast FMCW LiDAR sequence, 60 frames, generated in the container; authors' datasets are gated behind a Google Form)
demo: synthetic ego-vehicle FMCW sequence (4 moving objects, per-point Doppler) -> publisher_node -> detector_node -> tracker_node (roslaunch, Aq-car parameters) -> repo eval.py point-IoU MOTA vs. synthetic GT
run_command: docker build --progress=plain -t osrr/12w2__dopplertrack:demo . && docker run --rm --name osrr_dopplertrack osrr/12w2__dopplertrack:demo
result: partial
result_detail: "Full pipeline built and ran on a synthetic sequence: 60/60 frames tracked at ~9 ms/frame; eval.py MOTA 51.4%, recall 90%, 4/4 objects mostly tracked, 1 ID switch; the paper's datasets are only available on request"
fixes: focal pip 20.0 cannot see open3d wheels (upgrade pip); open3d installed --no-deps plus its import deps to avoid replacing the distutils PyYAML; pinned numpy/pandas/scipy for py3.8; added nlohmann-json3-dev (undeclared); eval wrapper registers a dataset and caps os.cpu_count for the per-box process pool
image_size: 5.76 GB
build_minutes: 4
work_minutes: 45
date: "2026-12-05"
---

## Summary

DopplerTrack is a learning-free FMCW-LiDAR multi-object tracker (ROS 1 Noetic, C++) with a Python
point-based-IoU MOT evaluation. The package builds cleanly in a `ros:noetic-perception-focal`
image. The authors' four datasets (Straight, Intersection, Aq-car, Aeva-car) are released only
through a Google Form request, so they are not in the repository. To exercise the method
end to end, I wrote a synthetic FMCW sequence generator (`docker/gen_synthetic.py`). The demo runs the
repository's three nodes unchanged and then the repository's `eval/eval.py`. All four
synthetic moving objects are detected and tracked, and the run reports MOTA 51.4%. The result is
`partial` because the paper's numbers on its own data could not be reproduced.

## Repository

- `src/publisher_node.cpp`: reads `.bin` frames (Aq: 6×float32 x,y,z,intensity,velocity,time; Aeva/HeLiPR format) and publishes `/fmcw_pc` at 10 Hz.
- `src/detector_node.cpp`: Doppler velocity reconstruction, velocity bucketing for the static/dynamic split, CVC clustering, min-area boxes, NMS. Publishes `/merge_detected_objects1`.
- `src/tracker_node.cpp`: Hungarian matching over direction "searchers", class priors, writes per-frame SUSTechPOINTS JSON.
- `eval/eval.py` + modified py-motmetrics: MOTA/MOTP with point-count IoU over `data/dynamic_pcd/<seq>/NNN.pcd`.
- `launch/dopplertarck_*.launch`: per-dataset parameters. No Dockerfile, no data, no tests.

## Steps

1. Read README, CMakeLists, the sources, launch files and eval. The data comes from a Google Form request only (`data/` holds only a README). The tracker includes `<nlohmann/json.hpp>`, which `package.xml` does not declare.
2. Wrote `Dockerfile` (`ros:noetic-perception-focal` + `nlohmann-json3-dev`, catkin_make Release). The first pip install failed:
   `ERROR: Could not find a version that satisfies the requirement open3d==0.18.0 (from versions: 0.10.0.0 ... 0.13.0)`.
   Fix: upgrade pip (`pip<25`).
3. Next failure: `error: uninstall-distutils-installed-package` (open3d's deps try to upgrade the apt PyYAML 5.3.1 that ROS uses).
   Fix: install `open3d==0.18.0 --no-deps`. Importing it then needed `plotly`, then `dash`, so I installed open3d's runtime deps explicitly (dash 2.18.2, werkzeug<3.1, nbformat, configargparse, ipywidgets, addict, pillow, matplotlib, scikit-learn, tqdm, pyquaternion), but not PyYAML.
   Pins: numpy 1.23.5, pandas 1.5.3, scipy 1.10.1, opencv-python-headless 4.8.1.78, shapely 2.0.6. The catkin build succeeded with only deprecation warnings (`pcl::uint32_t`).
4. Wrote `docker/gen_synthetic.py`. It ray-casts a 120°×25° FOV (0.2°/0.4° steps, about 37k points per frame) against a ground plane, two facades and poles, with the ego vehicle moving at 5 m/s. It adds 4 moving objects: an oncoming car, a faster car in the right lane, a cyclist, and a pedestrian walking diagonally. Doppler is (v_obj − v_ego)·ray, plus range and velocity noise. It writes Aq-format `.bin` files, `dynamic_pcd/NNN.pcd`, and MOT-format GT in the sensor frame (frames numbered from 1, as the tracker does).
5. Wrote `docker/demo_synthetic.launch` with the Aq-car parameters (ground −1.75 m, `use_car_flag=true`) and paths into `/demo`. `docker/run_demo.sh` starts roscore on port 11384, waits for all 60 JSON files, and stops the launch.
6. `eval.py` hard-codes its dataset table and relative paths, so `docker/eval_synthetic.py` loads it from a working copy of `eval/`, adds `Synthetic` to `dataset_configs` and calls `run_evaluation()` unchanged. It also overrides `os.cpu_count` to 2, because `distances.calculate_iou` creates a process pool of 0.8×CPU workers for every box pair.
7. First run: MOTA 51.4%. Most false positives are degenerate zero-width boxes on the flat side faces of the synthetic cars (the detector splits a single visible face into thin line clusters). Classes all come out as "Truck", because the tracker's height prior uses the roadside −7.3 m offset. I set the PASS threshold to MOTA ≥ 0.3 and all frames processed. Two identical reruns gave the same output (deterministic).

## Result

```
[demo] generating synthetic FMCW LiDAR sequence (60 frames)
[gen] wrote 60 frames, 210 GT boxes
[demo] running publisher_node -> detector_node -> tracker_node
[demo] tracker wrote 60/60 frame JSON files (SUSTechPOINTS format)
[demo] detector: 60 frames, mean 9.0 ms/frame
[demo] sample tracker output (frame 30):
   id=1 Truck      x=  21.94 y= -2.98  l=2.91 w=1.42  speed=4.12
   id=3 Truck      x=  35.34 y=  3.51  l=1.86 w=0.69  speed=13.02
   id=4 Truck      x=  12.64 y= -6.73  l=1.90 w=0.61  speed=2.46
   id=2 Truck      x=   3.15 y=  4.51  l=0.69 w=0.61  speed=6.71
[Result] ===============================
           IDF1   IDP   IDR  Rcll  Prcn GT MT PT ML FP FN IDs  FM  MOTA  MOTP IDt IDa IDm
Synthetic 67.2% 59.9% 76.7% 90.0% 70.3%  4  4  0  0 80 21   1   5 51.4% 0.506   0   1   0
[demo] MOTA=0.514 (threshold 0.3)
[demo] RESULT: PASS
```

The whole run takes about 30 s on CPU.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/12w2__DopplerTrack.git
cd 12w2__DopplerTrack
docker build --progress=plain -t osrr/12w2__dopplertrack:demo .
docker run --rm --name osrr_dopplertrack osrr/12w2__dopplertrack:demo
# with the authors' data (after requesting it):
docker run --rm -it -v /path/to/data:/catkin_ws/src/dopplertrack/data osrr/12w2__dopplertrack:demo bash -lc \
  'roscore -p 11384 & sleep 3; export ROS_MASTER_URI=http://localhost:11384; roslaunch -p 11384 dopplertrack dopplertarck_aq_car.launch'
# then in the container: cd /catkin_ws/src/dopplertrack/eval && python3 eval.py Aq-car
```

## Limitations / notes

- The paper's datasets are gated (Google Form; Aeva-car is derived from HeLiPR), so I could not check the paper's MOTA numbers. The synthetic scene is an idealised ray-cast (box-shaped objects, perfectly planar faces). It shows that the pipeline and evaluation work end to end, not that the paper's accuracy is reproduced.
- The tracker's classifier and JSON height use a hard-coded −7.3 m offset (roadside sensor), so on ego-vehicle data the class labels are unreliable ("Truck" for everything here). The MOT evaluation ignores classes.
- `roslaunch` does not exit when the publisher finishes; `run_demo.sh` waits for the JSON files and stops it.
- CPU only; no GPU path or need.
- Build logs: /data/ecervera/replication_scratch/12w2__DopplerTrack/build.log, build_final.log, run1.log, run_final.log.
