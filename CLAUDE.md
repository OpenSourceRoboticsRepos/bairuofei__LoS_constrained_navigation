# CLAUDE.md

## What this is

Realm (Bai, Yuan, Li, Guo, Yau, Xie, "Realm: Real-Time Line-of-Sight Maintenance in Multi-Robot Navigation with
Unknown Obstacles", ICRA 2025): a ROS 1 Noetic controller that keeps a multi-robot team connected under
line-of-sight (LoS) constraints while navigating through unknown obstacles. Each robot builds a visible region
from its 2D laser (spherical flipping + convex hull); the LoS distance of a neighbour to that region weights the
edges of a generalized Laplacian, and the gradient of the Fiedler value lambda2 is blended with the FAR-planner
navigation velocity. This repo holds only the controller; simulator, planners and mapping are in the companion
repo `bairuofei/realm_navigation_stack`.

## Layout

- `catkin_ws_connectivity/src/connectivity_exploration/` (catkin package):
  - `src/scan_filter.cpp`, `src/pub_flipped_convexhull.cpp` - laser filtering and visible region
    (`/robot_N/vertices_convexhull`).
  - `scripts/multi_navigation.py` (navigation controller), `multi_exploration.py` (exploration),
    `GeneralizedLaplacianWithSensitivity.py` (weights, Laplacian, gradient), `GraphMST.py` (topology
    selection), `Recorder.py`, `Robot.py`, `utils.py`.
  - `launch/run_four_navigation.launch`, `run_four_exploration.launch`, `run_three_exploration_forest.launch`
    (all start RViz); `param/clutter_env.yaml`, `controller.yaml`, ...; `param/tasks/` (per-environment
    start/target files) is git-ignored and not published.
- Robots are moved kinematically: the controller publishes `/gazebo/set_model_state` (30 Hz). The fusion of
  `d_ij, d_ji` in the code is `min` with derivative 1; the paper's Eq. 6 weighted sum is commented out.
- `assets/`, `supplementary.pdf` - figures / supplementary material.

## Build / run (upstream README)

Ubuntu 20.04 + ROS Noetic. Build `realm_navigation_stack` (with submodules) and `catkin_ws_connectivity` with
`catkin build`; `roslaunch vehicle_simulator four_robot.launch` (+ `multi_slam_realm multi_connect_karto.launch`
for exploration), then the controller launch files of this repo.

## Docker (replication)

- `Dockerfile` (`osrf/ros:noetic-desktop-full`): apt catkin-tools, open_karto, sparse_bundle_adjustment, p2os,
  scipy, networkx; clones `realm_navigation_stack` at `REALM_STACK_COMMIT=3d8d4d5` with submodules into
  `/realm_ws` (`CATKIN_IGNORE` on `joystick_drivers`), rosdep, `catkin build -j3`; builds this repo in `/los_ws`
  extending it; copies `docker/` and `docker/tasks/*.yaml` into `param/tasks/`. CPU only (~4.9 GB, ~4-6 min).
  The header comment still names `wide_grid` as the default world; `run_demo.sh` defaults to `clutter`.
- `docker/realm_demo.launch` - headless copy of `four_robot.launch` + `run_four_navigation.launch`
  (`gazebo_gui=false`, no RViz), same controller parameters; args `world_name`, `exp_suffix`, `enable_mst`,
  `save_folder`.
- `docker/tasks/env_clutter_demo.yaml` - replication task: 4 robots start at (-3..3, 0), targets (-7,28),
  (-2.5,29), (2.5,29), (7,28) in the self-contained `clutter` world (9 boxes, 6 cylinders). `wide_grid` and the
  other worlds include unpublished models from `/home/ruofei/building_editor_models/`.
- `docker/realm_variant.py` - runs upstream `multi_navigation.main()` unchanged (`realm`) or monkey-patched
  baselines: `softmin` (Softmin fusion, paper Fig. 5), `eq6` (paper Eq. 6 weighted fusion, c=3), `noconn` (no
  connectivity velocity).
- `docker/realm_monitor.py` - independent ground-truth evaluator: intersects robot-robot segments with the
  world's boxes/cylinders (range 30 m), logs lambda2, LoS-graph connectivity, path lengths, minimum distance to
  target; writes `summary.json`.
- `docker/run_demo.sh` (default CMD): for each of `VARIANTS` (default `realm`) x `REPEATS` (default 1): ROS master
  on `ROS_MASTER_PORT` (default 11300+`ROS_DOMAIN_ID`), `GAZEBO_MASTER_URI` on `GAZEBO_PORT` (11345+domain),
  waits for every `vertices_convexhull` (one retry if gzserver segfaults on spawn), starts the controller,
  publishes `/stop false`, monitors until `DEMO_TIMEOUT` (420 s) or the controller stops. A run is PASS when the
  controller prints `navigation success: True`, 4/4 robots came within 1.5 m of their targets and the
  ground-truth LoS graph was connected >= 95% of samples. `[demo] RESULT: PASS` if at least half of the Realm runs
  pass. Other env: `WORLD`, `TASK`, `ENABLE_MST`, `RESULTS=/results` (per-run logs, Recorder pickles,
  `summary.json`).

```bash
docker build --progress=plain -t osrr/bairuofei__los_constrained_navigation:demo .
docker run --rm --name osrr_realm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=223 \
    osrr/bairuofei__los_constrained_navigation:demo
# baselines / repeats, results kept on the host
docker run --rm --name osrr_realm -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=223 \
    -e VARIANTS="realm softmin eq6 noconn" -e REPEATS=2 -v $PWD/results:/results \
    osrr/bairuofei__los_constrained_navigation:demo
```
No GPU (CPU ray casting in Gazebo, no networks), no data download. Each run takes ~2.5-3.5 min (17 s simulator
start, settle time, 70-150 s navigation).

Replication result (first run + rerun 2026-12-10): Realm reached all 4 targets with lambda2 > 0 and the
ground-truth LoS graph connected 100% in 8/12 runs (3/3 at host load 11-14, 1/4 at 22-30, 4/5 starting below 3);
baselines worse (Eq. 6 1/5, Softmin 0/4, no connectivity 0/4), matching the paper's qualitative claims (the paper
has no tables).

Known issues: success depends on host CPU load - the controller misses its 30 Hz period and gzserver with 4 CPU
lidars runs slower than real time, so the controller's laser-based LoS check (`d_los_min`) can see a spurious
disconnection and freeze the team although the ground-truth LoS graph is still connected. A robot that reached its
target can drift afterwards (only the connectivity term acts on it), so "reached" uses the minimum distance.
gzserver occasionally segfaults on a restart in the same container (one automatic retry). The paper's Env. 1/2
exploration runs and the README's `wide_grid` task were not reproduced (unpublished task files / models);
exploration is built but not run.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/bairuofei__los_constrained_navigation:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/bairuofei__los_constrained_navigation:demo osrr/bairuofei__los_constrained_navigation:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
