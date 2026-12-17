# CLAUDE.md

This file gives guidance to Claude Code (claude.ai/code) when it works with code in this repository.

## What this is

ROG-Map (IROS 2024, HKU MaRS Lab) is a robocentric occupancy grid map for large-scene,
high-resolution LiDAR-based motion planning. It is a header and library ROS 1 (Noetic) catkin
package. Its main features are zero-copy map sliding (a ring buffer indexed by global
coordinates), incremental map expansion, and a counter-based multi-resolution map: a
probabilistic map plus a coarser inflation map. It also has incremental frontier extraction and
a sliding ESDF. Planning examples (A*, RRT*) and a cut-down MARSIM LiDAR simulator are bundled.

## Layout

- `rog_map/`: the library (`librog_map.a`, catkin package `rog_map`).
  - `include/rog_map/rog_map_core/sliding_map.h`, `counter_map.h`, `config.hpp`: the sliding
    ring-buffer base and the configuration loaded from the ROS parameter server (`rog_map/...`).
  - `src/rog_map/prob_map.cpp`: log-odds occupancy update with raycasting, the cache update and the
    per-frame timing log.
  - `inf_map.cpp`, `counter_map.cpp`: the inflation map at `inflation_resolution`, with counters
    that track occupied and unknown children.
  - `esdf_map.cpp`: the local sliding ESDF (adapted from Fast-Planner).
  - `rog_map.cpp`: `ROGMap`, the public API: `updateMap(cloud, pose)` or ROS callbacks
    (`ros_callback.enable`), the `isOccupied*`, `isLineFree` and `boxSearch` queries, and visualisation
    publishers under `~rog_map/{occ,inf_occ,frontier,esdf,...}`.
  - `include/utils/raycaster.{h,cpp}`: 3-D DDA ray traversal, used by `isLineFree` and the map
    update.
  - `log/`: `rm_performance_log.csv` (per frame: Total, Raycast, Update_cache, Inflation in
    seconds, plus point, cache and inflation counts) and `rm_info_log.csv` are written here at
    run time (`ROOT_DIR` is compiled in). `plot_performance_log.py` plots them.
- `examples/rog_map_example/`: `astar_example_node`, `rrt_example_node` (planners in
  `include/rog_astar`, `include/rog_rrt`), `marsim_example_node`, the configs in `config/` and
  `PCD/small_forest_002.pcd` (2.28 M points).
- `examples/MARSIM/`: `map_generator` (publishes a PCD as `/map_generator/global_cloud`),
  `perfect_drone_sim` (`/planning/pos_cmd` in, `/lidar_slam/odom` out), `local_sensing`
  (`pcl_render_node` CPU LiDAR renderer, `opengl_render_node` GPU), `mars_quadrotor_msgs`
  (package `quadrotor_msgs`), `test_interface` (launch files and `pcd/random_map_8_1278.pcd`),
  `odom_visualization`, `rviz_plugins`.

## Build

catkin_make workspace. The CMakeLists use relative include paths (`../../../devel/include`),
so the repo must be cloned as `<ws>/src/ROG-Map`.

```bash
sudo apt-get install ros-noetic-rosfmt libglfw3-dev libglew-dev libeigen3-dev libdw-dev
sudo ln -s /usr/include/eigen3/Eigen /usr/include/Eigen
cd <ws> && catkin_make -DCMAKE_BUILD_TYPE=Release
```

## Run

```bash
roslaunch rog_map_example astar_example.launch     # RViz, 3D Nav Goal (G) picks start and goal
roslaunch rog_map_example rrt_example.launch
roslaunch test_interface single_drone_os128.launch  # MARSIM; then:
roslaunch rog_map_example marsim_example.launch     # keyboard control (WASD)
```

The example nodes run one built-in query (`example_start` and `example_goal` in the yaml), then
plan between each pair of `/goal` PoseStamped messages. The node fixes z to 1.0. The A* click
query has a 0.1 s budget. The RRT* click query has a 0.1 s or 10000-node budget, unless
`visualize_process_en` is true.

## Docker (replication)

`Dockerfile` (root) is built on `osrf/ros:noetic-desktop-full`. It installs the README's
dependencies, copies the repo to `/rog_ws/src/ROG-Map` and runs `catkin_make` with
`MAKE_JOBS=3` by default. All packages are built, including MARSIM and the RViz plugins. The
image runs as the non-root user `rog`.

```bash
docker build -t rog-map .
docker run --rm rog-map            # headless demo, ~2 min CPU, ends with [demo] RESULT: PASS|FAIL
docker run --rm -it rog-map bash
```

`docker/run_demo.sh` (the default CMD) does the following:

1. Runs `docker/launch/planner_demo.launch planner:=astar`: the same node and yaml as
   `astar_example.launch`, without RViz, with `visualize_process_en` false. It checks the built-in
   example query, then runs `docker/planner_check.py`. That script sends three `/goal` queries,
   receives `nav_msgs/Path` on `/rm_node/astar_final_path`, and checks the endpoints, the length
   and the minimum clearance to the raw PCD points (it must be at least 0.1 m).
2. Does the same for RRT* (`/rm_node/rrt_path`).
3. Runs `docker/launch/marsim_demo.launch`: map_pub, perfect_drone, `pcl_render_node` (OS-128, CPU)
   and `marsim_example_node`, without RViz or the keyboard. `docker/marsim_check.py` flies the drone
   along y 0 → 40 → -40 → 0 m at 4 m/s, longer than the 50 m local map. It checks the following:
   the precision of the occupied voxels against the ground-truth PCD, map sliding (the occupied
   region follows the drone and goes beyond the initial ±25 m), and that the inflation, frontier
   and ESDF outputs are produced.
4. `docker/perf_summary.py` summarises `rog_map/log/rm_performance_log.csv`.

Set `DEMO_OUT=/some/dir` (mounted and writable) to keep the logs and CSVs. Without it they go
to a `mktemp -d` directory. Set `ROS_MASTER_URI` to use a non-default roscore port.

### Known upstream issue: RayCaster can loop forever

`RayCaster::step()` (`rog_map/include/utils/raycaster.cpp`) stops only when the current cell
index equals the end cell index exactly. It has no step limit. If the end point lies exactly on
a cell corner, the DDA can step past the end cell. The loop then never ends, and
`ROGMap::isLineFree` (and so the RRT* node) hangs at 100 % CPU. Two or more coordinates of the
end point must be multiples of the resolution, for example the RViz-style click (5, 15) with
z = 1.0. A standalone test showed this for 45 % of random rays to (5.0, 15.0, 1.0) at 0.2 m.
Rays to random end points, or to points with only z on a boundary, were not affected. The demo
avoids such coordinates. A fix would be to stop when the ray parameter goes past `t_max`, or
to cap the steps at the L1 cell distance plus one.
