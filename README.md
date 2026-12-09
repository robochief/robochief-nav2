# robochief-nav2

Nav2 plugins for the RoboChief kiwi drive, ported from `robochief-ros2-control`'s `wp_follower` and
`robochief-navigation`'s `grid_planner`, plus a bringup for single robots and for FMS-orchestrated
fleets. Clone into a colcon workspace's `src/` (ROS 2 Humble).

| Package | Contents |
|---|---|
| `robochief_nav2_trajectory` | **TrajectoryController** (`nav2_core::Controller`): re-times any path under the robot's limits (C++ port of `path_trajectory.py`, identical to 0.0 mm, see `test/compare_python.py`), tracks it with feedforward + P, compensates pose latency, and slows the reference clock before obstacles. **SplinePlanner** (`nav2_core::GlobalPlanner`): A* on the costmap's exact distance field, line-of-sight pruning, Catmull-Rom spline checked for clearance. **ViconLayer** (costmap layer): the Vicon obstacle cloud as lethal cells, replaced every message. |
| `robochief_nav2_bringup` | `nav2.yaml`, behaviour tree, `nav2.launch.py` (one robot), `robot.launch.py` (namespaced fleet robot), `map.launch.py` + `fms_map.py` (robochief-fms map → Nav2 map), `fake_base.py` (sim drive), sim harness (`sim_robot.py`, `compare.sh`, `plot_compare.py`), `fleet.rviz`. |

## Use

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
ros2 launch robochief_nav2_bringup nav2.launch.py planner:=Spline      # Spline | Smac | ThetaStar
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
