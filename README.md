# robochief-nav2

Nav2 for the RoboChief kiwi drive: bringup for single robots and for FMS-orchestrated fleets, plus
the sim harness. The plugins (`wp_follower` and `grid_planner` ported to C++) come from the
`robochief_nav2_plugins` submodule. Clone into a colcon workspace's `src/` with its submodule (ROS 2 Humble):

```bash
git clone --recurse-submodules git@gitlab.tu-dortmund.de:flw/robochief/robochief-nav2.git src
# already cloned: git submodule update --init
```

The plugins live in their own repo, so `robochief_formation` and this bringup share one copy. If
`robochief_nav2_plugins` is also in the same workspace from elsewhere (e.g. `robochief_ws`), colcon
sees it twice: keep one.

| Package | Contents |
|---|---|
| `robochief_nav2_plugins` (git submodule: [robochief-nav2-plugins](https://gitlab.tu-dortmund.de/flw/robochief/robochief-nav2-plugins)) | **TrajectoryController**, **SplinePlanner**, **ViconLayer** (and the formations' SE2PathTracker). Their README documents the plugins and parameters. |
| `robochief_nav2_bringup` | `nav2.yaml`, behaviour tree, `nav2.launch.py` (one robot), `robot.launch.py` (namespaced fleet robot), `map.launch.py` + `fms_map.py` (robochief-fms map → Nav2 map), `fake_base.py` (sim drive), sim harness (`sim_robot.py`, `compare.sh`, `plot_compare.py`), `fleet.rviz`, `sim.launch.py` + `sim.rviz` (one sim robot to drive by hand), `warehouse.launch.py` + `warehouse.yaml` + `humans.py` (Gazebo warehouse with walking humans), `lab.launch.py` + `lab.sh` + `lab_rviz.sh` (real robot in the Vicon lab). |
| `robochief_nav2_rviz` | RViz panel "Navigation": Nav2's own (status, ETA, pause / reset, waypoints) plus a **Dock** button (the goal of `dock.py`; needs TF frame `dock`). In `warehouse.rviz` and `lab.rviz`. PC only: on a robot without RViz build with `--packages-skip robochief_nav2_rviz`. |

## Demo

`ros2 launch robochief_nav2_bringup warehouse.launch.py show_bt:=true` (Gazebo, see [Use](#use)).

**Docking** (the Dock button, 2x speed): drive to 1 m in front of the dock, then back up until the AprilTag is 10 cm behind
the robot. Right: the behaviour tree viewer, running node in blue.

![Docking with the behaviour tree viewer](docs/docking.gif)

**Waypoints** (1.5x speed): set with the "Nav2 Goal" tool, then "Start Nav Through Poses" in the Navigation panel.

![Waypoints from the RViz panel](docs/waypoints.gif)

| RViz with the Navigation panel | Behaviour tree viewer |
|---|---|
| ![RViz](docs/rviz.png) | ![Behaviour tree viewer](docs/bt_viewer.png) |

## Use

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
ros2 launch robochief_nav2_bringup nav2.launch.py planner:=Spline      # Spline | Smac | ThetaStar
# one sim robot on an FMS map, RViz "2D Goal Pose" sends goals (map:=, x:=, y:=, max_vel:=, planner:=)
ROS_DOMAIN_ID=131 ROS_LOCALHOST_ONLY=1 ros2 launch robochief_nav2_bringup sim.launch.py   # + coverage: "Publish Point" corners, "2D Pose Estimate" start
# RoboChief URDF in the Gazebo small warehouse, humans:=true adds walking people (lidar costmaps on the SLAM map, ground-truth pose as Vicon).
# Needs robochief_gazebo (robochief_ws) and small_warehouse_world (sim_ws) sourced first. localization:=truth|amcl|odom gui:=
ros2 launch robochief_nav2_bringup warehouse.launch.py
# Docking in it: plan to 1 m in front of the dock, then Nav2's BackUp until the AprilTag is 0.10 m behind the rear edge
# (config/docking.xml, robochief_docking_bt_nodes). rear_camera:=d455|d435|d405|none dock:="x y yaw"|none
ros2 run robochief_nav2_bringup dock.py      # or the Dock button in RViz
# Waypoints in RViz: "Waypoint / Nav Through Poses Mode", set each with the "Nav2 Goal" tool, then "Start Nav Through Poses"
# (no stops, only the last heading counts) or "Start Waypoint Following" (stops at each, with its heading)
# Behaviour tree live in the browser (port 8099), active node highlighted: show_bt:=true on nav2 / warehouse / lab.launch.py
# (rc08: LAB_ARGS="show_bt:=true" lab.sh start, then http://<robot>:8099), or on any PC in the same ROS domain:
ros2 run robochief_nav2_bringup bt_viewer.py
# real robot in the Vicon lab (rc08, workspace ~/nav2_ws next to ~/ros2_ws with robochief-ros2-control rc08-nav and
# robochief-navigation vicon-nav): control stack + Vicon obstacles + this stack, every Vicon object in the costmaps
MAX_VEL=0.5 MAX_ACC=1.0 ~/nav2_ws/install/robochief_nav2_bringup/lib/robochief_nav2_bringup/lab.sh start|stop|status   # on rc08
src/robochief_nav2_bringup/scripts/lab_rviz.sh                                                                    # on the PC
# FMS fleet (robochief-fms, branch nav2-fleet): 6 namespaced sim robots on a racetrack map
WAREHOUSE_AUTO=0 FMS_GRANT_AHEAD=12 NAV_MODE=nav2 N=6 V_MAX=5.0 \
  SPAWN="-9.0 -1.5;-9.0 0.0;-9.0 1.5;9.0 -1.5;9.0 0.0;9.0 1.5" ./run.sh --sim --broker localhost --map racetrack_4.yaml
# compare with the Python stack (wp_follower + nav2_bridge) on the same sim robot
src/robochief_nav2_bringup/scripts/compare.sh cpp|py route|boxes|cross|block [Spline|Smac|ThetaStar] [log.npz]
```

In a fleet the FMS plans the route; `nav2_relay.py` (robochief-fms) sends each run to the robot's
`follow_path`, so the TrajectoryController executes it directly. NavigateToPose still plans on `/map`.

## Sim results (2026-12-09)

- Open route, 9 goals: 22.5 s vs 26.7 s for the Python stack, same arrival error (25-60 mm),
  stack CPU 9 s vs 44 s.
- racetrack_2 through the FMS, 2 robots swapping sides: 5.0 m/s in the corridors, 2-3 m/s between
  the shelves, 22.8 s.

## Open

- **Avoidance:** the controller only slows or stops on the planned path, and the BT re-plans after
  `block_timeout`. Wanted: a map-aware, speed-limited swerve.
- Robots don't see each other in their costmaps (only the FMS traffic reservations keep them apart).
- Not run on a real robot yet: needs `map→base_link` TF from Vicon and the omni controller's `cmd_vel`.
- The trajectory code is duplicated with `path_trajectory.py` in robochief-ros2-control.
