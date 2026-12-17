---
venue: IROS
year: 2023
repo: mcubelab__pbal
url: https://github.com/mcubelab/pbal
commit: eac3e1b
paper: "Object Manipulation Through Contact Configuration Regulation: Multiple and Intermittent Contacts"
languages: Python
ros: ROS 1 Noetic (only rospy import + catkin message generation; replay runs without a ROS master)
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/fetch_data.sh, docker/run_ablation.py, docker/run_demo.sh
base_image: ros:noetic-ros-core-focal
gpu_required: "no"
data: downloaded (authors' Dropbox IROS_ablation_data experiments 0002-0004, pickle + near-cam AVI, ~101 MB)
demo: Replays the paper's ablation (Table I) from the authors' recordings with src/Modelling/ablation_analysis01.py - GTSAM factor-graph contact estimator with live vision (K+V) and without (K only) vs. vision heuristic (V only) - and prints RMSE [cm] next to the paper's values
run_command: docker build --progress=plain -t osrr/mcubelab__pbal:demo . && docker run --rm --name osrr_pbal --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/mcubelab__pbal:demo
result: partial
result_detail: "Table I reproduced on the 3 recorded trials (V only / K+V / K only, cm): wall pivot 3.28/1.56/1.54 vs paper 3.28/1.68/1.66, triangle pivot 0.74/0.62/1.03 vs 0.74/0.62/1.00, object corner 0.38/0.63/0.34 vs 0.38/0.53/0.34 (unseeded run); K+V and K only vary with the random vision shape prior (wall pivot 1.35-5.55 cm over 4 runs); ~2.5 min CPU"
fixes: Dropbox share is 7 GB as one zip -> listed the folder via Dropbox's list_shared_link_folder_entries and fetch only the 6 ablation files by per-file link; pbal/msg must be generated (pbal_msg_helper imports pbal.msg) -> catkin_make -j3 in /opt/ws + entrypoint sourcing devel/setup.bash; numpy pinned 1.24.4 (pickles reference numpy.core.numeric); hard-coded lab data path replaced by PBAL_DATA in a wrapper calling the upstream ablation functions; PBAL_SEED added to seed Python random used by the vision shape prior (unseeded upstream)
image_size: 3.1 GB
build_minutes: 6
work_minutes: 55
date: "2026-12-17"
---

## Summary

`pbal` is the Python (ROS 1 package) implementation of the contact-configuration-regulation
estimator/controller (Taylor, Doshi, Rodriguez). The controllers need the Franka Panda,
but `ros_manager(load_mode=True)` replays recorded experiments (`.pickle` of all topics +
near-camera `.avi`). The paper's quantitative result is Table I, an ablation of the
factor-graph contact estimator: V only (vision heuristic), K+V (kinematic estimator with
live vision), K only (kinematic estimator with a vision shape prior but no live vision),
RMSE of contact vertex positions against known ground/wall coordinates on three trials.
`src/Modelling/ablation_analysis01.py` contains exactly this evaluation, and the recordings
are in the authors' Dropbox (`IROS_ablation_data`). The Docker image replays all three
trials headless on CPU in about 2.5 minutes and reproduces Table I closely, with
run-to-run spread caused by an unseeded random sample in the vision shape prior.

## Repository

- ROS 1 catkin package `pbal` (17 custom messages), Python 3 code in `src/` (Estimation,
  Modelling, ControlandExecution, HAL, Helpers, PlottingandVisualization, Deprecated).
- Deps: gtsam Python bindings (CustomFactor), cvxopt, OpenCV, numpy/scipy/matplotlib, rospy.
- No Dockerfile, no tests runnable without data; README points to a Dropbox folder of
  experiment recordings (7 GB in total, 167 pickles + videos).
- Single commit on HEAD `eac3e1b` (2023-03-06).

## Steps

1. Read README, `ros_manager.py` (load mode), `ablation_analysis01.py`. The `__main__` of the
   ablation script lists the three trials and their ground-truth parameters
   (`wall_pivot_ablation` on experiments 0002 and 0003, `hand_corner_rotate_ablation` on 0004,
   path `/home/thecube/Documents/pbal_experiments/IROS_ablation_data`).
2. Data: the README Dropbox link with `dl=1` serves a single 7.06 GB zip (streamed; a partial
   download showed the folder layout). The folder HTML listing is JS-rendered, so I listed it
   through Dropbox's `list_shared_link_folder_entries` endpoint (public, no account) and
   downloaded only `IROS_ablation_data/test_data-experiment000{2,3,4}{.pickle,_near_cam_color_image_raw.avi}`
   (~101 MB) with per-file `scl/fo/.../<file>?rlkey=...&dl=1` links -> `docker/fetch_data.sh`.
   Pickles only reference `numpy.dtype` / `numpy.core.numeric._frombuffer` (checked with
   pickletools before loading) and already contain `/polygon_vision_estimate`.
3. Paper Table I values taken from arXiv 2310.00798 (HTML version).
4. Dockerfile on `ros:noetic-ros-core-focal` (Python 3.8) with pip numpy 1.24.4, scipy,
   matplotlib, cvxopt 1.3.2, opencv-python-headless, gtsam 4.2. First run failed:
   `ModuleNotFoundError: No module named 'pbal'` (`Helpers/pbal_msg_helper.py` imports
   `pbal.msg`) -> added catkin + message_generation + geometry_msgs, `catkin_make -j3` in
   `/opt/ws` with the repo symlinked, entrypoint sources `devel/setup.bash`.
5. `docker/run_ablation.py` imports `Modelling.ablation_analysis01` and calls the upstream
   functions with the `__main__` parameters and `PBAL_DATA` path; `docker/run_demo.sh` runs
   the three trials, parses the `RMSE_*` lines, prints a table against the paper and
   `[demo] RESULT: PASS|FAIL` (PASS = all trials finished with finite RMSEs). Runs as
   non-root user `pbal`; logs go to `mktemp -d` or `DEMO_LOG_DIR`.
6. Repeated runs of `object_corner` gave different K+V / K-only values (e.g. K only 4.61 cm
   once, 0.34-0.41 cm otherwise) although V only was identical. Cause: the shape prior from
   the first camera frame (`image_segmentation.fast_polygon_estimate`) samples boundary
   points with unseeded Python `random` (the printed prior vertices differed between runs).
   Fixing `PYTHONHASHSEED` / thread counts did not help; seeding `random` did (two runs with
   `PBAL_SEED=0` identical). Added `PBAL_SEED` (default 0, `none` = upstream behaviour).
7. Ran the full demo unseeded and with seeds 0, 1, 2 (all `--cpus=3`, CPU only,
   `NVIDIA_VISIBLE_DEVICES=void`; build with `catkin_make -j3`).

## Result

Unseeded full run (upstream behaviour):

```
[demo] running wall_pivot ...
[demo] wall_pivot: exit 0, 60 s
[demo] running triangle_pivot ...
[demo] triangle_pivot: exit 0, 44 s
[demo] running object_corner ...
[demo] object_corner: exit 0, 45 s
[demo] RMSE of contact-vertex estimates [cm]:
trial               V only (ours/paper)       K+V (ours/paper)    K only (ours/paper)
wall_pivot          3.28348 / 3.28         1.55533 / 1.68          1.5353 / 1.66
triangle_pivot     0.735417 / 0.74        0.623988 / 0.62         1.03129 / 1.00
object_corner      0.379279 / 0.38         0.62512 / 0.53        0.337647 / 0.34
[demo] RESULT: PASS
```

Spread over seeds (K+V / K only, cm):

| trial | seed 0 (default) | seed 1 | seed 2 | unseeded | paper |
|---|---|---|---|---|---|
| wall pivot | 1.77 / 1.75 | 5.55 / 5.34 | 1.38 / 1.35 | 1.56 / 1.54 | 1.68 / 1.66 |
| triangle pivot | 0.97 / 1.36 | 0.64 / 1.02 | 0.79 / 1.17 | 0.62 / 1.03 | 0.62 / 1.00 |
| object corner | 0.58 / 0.34 | 0.47 / 0.39 | 0.57 / 0.34 | 0.63 / 0.34 | 0.53 / 0.34 |

V only is 3.28 / 0.74 / 0.38 cm in every run (matches the paper to 2 decimals). Medians over
the four runs are within ~15 % of the paper for every cell, and the paper's qualitative
conclusions hold in most runs (estimators beat vision on the wall pivot; K only best at the
object corner; on the triangle pivot K+V < V only holds in only 2 of 4 runs).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/mcubelab__pbal.git
cd mcubelab__pbal
docker build --progress=plain -t osrr/mcubelab__pbal:demo .
docker run --rm --name osrr_pbal --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/mcubelab__pbal:demo
# one trial / other seed / upstream unseeded behaviour:
docker run --rm -e DEMO_TRIALS=object_corner -e PBAL_SEED=none osrr/mcubelab__pbal:demo
```

The build downloads ~101 MB from the authors' public Dropbox folder.

## Limitations / notes

- V only RMSE comes from the vision estimates stored in the pickles (`/polygon_vision_estimate`),
  not recomputed (upstream `update_pickle_with_fast_vision` rewrites the pickle in place);
  K+V and K only are recomputed by the GTSAM estimator from the raw recorded F/T, pose and
  camera data.
- Results depend on the random shape prior; the paper reports one run per trial. Seed 1
  gives a 3x larger wall-pivot error (5.5 cm), so the estimator is sensitive to the prior.
- Trial-to-experiment mapping (0002 wall pivot, 0003 triangle pivot, 0004 object corner)
  is inferred from the `__main__` block and confirmed by the exact V-only match.
- Controllers, live nodes and the other demos (Section VII) need the Franka robot, cameras
  and AprilTags; not replicated. No GPU code; CPU only.
- `.dockerignore` (excludes `.git`) added.

## Reviewer note (2026-12-17)

Downgraded from success to partial.
- The V-only column is read from vision estimates stored in the pickles, not recomputed, so its exact match says nothing about the code.
- The recomputed K+V and K-only columns depend strongly on the unseeded shape prior. The wall pivot ranges from 1.35 to 5.55 cm over 4 runs, against the paper's 1.68/1.66. The paper's triangle-pivot ordering (K+V better than V only) appears in only 2 of the 4 runs.
- The robot controllers and the Section VII demos need the Franka robot and were not run.

Checked in the source:
- `random.randint` in src/Estimation/image_segmentation.py:89 and :94, inside `fast_polygon_estimate`, with no seed.
- The hard-coded `read_path = '/home/thecube/Documents/pbal_experiments/IROS_ablation_data'` at ablation_analysis01.py:506.
- `from pbal.msg import` at src/Helpers/pbal_msg_helper.py:2.
- The demo log ends with `[demo] RESULT: PASS`.
- Only untracked files were added to the repo.
