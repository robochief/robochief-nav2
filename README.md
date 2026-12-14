# robochief-nav2

[Nav2](https://nav2.org) for RoboChief, a holonomic robot with three omni wheels (ROS 2 Humble): time-optimised
trajectories, obstacle avoidance, waypoints, coverage and AprilTag docking, with a Gazebo demo.

**Docking** (2x speed): the robot drives to 1 m in front of the dock, then backs up until the AprilTag is 10 cm
behind it. Right: the behaviour tree viewer, with the running node in blue.

![Docking with the behaviour tree viewer](docs/docking.gif)

**Waypoints** (1.5x speed), set in RViz.

![Waypoints from the RViz panel](docs/waypoints.gif)

| RViz with the Navigation panel | Behaviour tree viewer |
|---|---|
| ![RViz](docs/rviz.png) | ![Behaviour tree viewer](docs/bt_viewer.png) |

## Install

The plugins come as a submodule, hence `--recurse-submodules`.

```bash
sudo apt install ros-humble-desktop ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control
mkdir -p ~/robochief_ws/src && cd ~/robochief_ws/src
git clone https://github.com/robochief/robochief-ros2-control.git
git clone https://github.com/robochief/robochief-description.git
git clone https://github.com/robochief/robochief-gazebo.git
git clone --recurse-submodules https://github.com/robochief/robochief-nav2.git
git clone -b ros2-devel https://github.com/FLW-TUDO/small-warehouse-world.git
cd ~/robochief_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

On a robot without RViz, add `--packages-skip robochief_nav2_rviz` to the build command.

## Gazebo demo

```bash
ros2 launch robochief_nav2_bringup warehouse.launch.py show_bt:=true
```

- **Goal:** the "Nav2 Goal" tool in RViz.
- **Waypoints:** select "Waypoint / Nav Through Poses Mode" in the Navigation panel and set each waypoint with the
  "Nav2 Goal" tool. "Start Nav Through Poses" drives through them without stopping, "Start Waypoint Following"
  stops at each one.
- **Docking:** the "Dock" button in the panel, or `ros2 run robochief_nav2_bringup dock.py`.
- **Behaviour tree:** with `show_bt:=true`, open <http://localhost:8099>.

| Launch argument | Default | Meaning |
|---|---|---|
| `humans` | `false` | Add walking people |
| `localization` | `truth` | `truth` (Gazebo ground truth), `amcl` or `odom` |
| `planner` | `Spline` | `Spline`, `Smac` or `ThetaStar` |
| `rear_camera` | `d455` | `d455`, `d435`, `d405` or `none` |
| `dock` | `-6.55 1.2 0.0` | Dock pose "x y yaw", or `none` |
| `gui` | `true` | Show the Gazebo window |

## Lightweight demo without Gazebo

```bash
ros2 launch robochief_nav2_bringup sim.launch.py
```

This starts one ideal robot on a grid map. "2D Goal Pose" sends a goal. For coverage, click the corners of an area
with "Publish Point", then set the start with "2D Pose Estimate". Use your own map with `map:=<grid map.yaml>`, in
the format of `robochief_nav2_bringup/maps/racetrack_grid.yaml`.

## On your robot

`nav2.launch.py` starts the stack. It drives on `/cmd_vel` and needs:

- `/odom` and `odom → base_link`, from [robochief-ros2-control](https://github.com/robochief/robochief-ros2-control)
- `map → odom`, from a localization of your choice (AMCL, SLAM, motion capture)
- a source of obstacles: with `params_extra:=<path>/config/warehouse.yaml`, a static `/map` and a 2D lidar on
  `/scan`; by default, a `PointCloud2` of obstacles on `/vicon_obstacles`

> **Status:** point-to-point navigation is validated on the real robot, with motion capture for localization and
> obstacles: six runs of up to 26 m at up to 5.2 m/s, with a tracking error of 5 to 8 cm rms. Docking and area
> coverage have been tested in simulation only. Start with low `max_linear_vel` and `max_linear_acc` in
> `config/nav2.yaml`, and keep an emergency stop within reach.

## Packages

| Package | Contents |
|---|---|
| [`robochief_nav2_plugins`](https://github.com/robochief/robochief-nav2-plugins) (submodule) | Trajectory controller, spline planner, costmap layer, coverage server and docking nodes, with their parameters |
| `robochief_nav2_bringup` | Configuration, behaviour trees, launch files, simulation, docking and the behaviour tree viewer |
| `robochief_nav2_rviz` | RViz panel: Nav2's own panel plus docking |

## Known limitations

- In a fleet, robots do not see each other in their costmaps; a fleet manager has to keep them apart.

## RoboChief repositories

| Repository | Contents |
|---|---|
| [robochief-ros2-control](https://github.com/robochief/robochief-ros2-control) | Hardware interface, drive controller and robot bringup |
| [robochief-description](https://github.com/robochief/robochief-description) | URDF and meshes |
| [robochief-gazebo](https://github.com/robochief/robochief-gazebo) | Gazebo Classic simulation |
| [robochief-nav2](https://github.com/robochief/robochief-nav2) | Nav2 bringup, docking, RViz panel |
| [robochief-nav2-plugins](https://github.com/robochief/robochief-nav2-plugins) | Nav2 controller, planner and costmap plugins |

Project page: [robochief.github.io](https://robochief.github.io)

## License

Copyright 2026 TU Dortmund University. Licensed under the [Apache License 2.0](LICENSE). See [NOTICE](NOTICE) for third-party material.
