# roboracer_prm_planner

Probabilistic roadmap (PRM) path planner on the occupancy grid from `/map`.
It samples free points on the map, connects nearby points that have a clear straight line between them, and finds the shortest route with Dijkstra.

The start and goal are set in RViz, and the path is published as `nav_msgs/Path` on `/prm_path`.

> The planner only **plans** a path. It does not drive the car: a path follower is not part of this package yet.

---

## Build

```bash
colcon build --symlink-install --packages-select roboracer_prm_planner
source install/setup.bash
```

## Run

Every new terminal:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### Terminal 1: Gazebo + SLAM + RViz + planner

```bash
ros2 launch roboracer_prm_planner prm_planner.launch.py
```

RViz opens about 9 s after Gazebo, with the map and the PRM path (green) already shown.

### Terminal 2: move the car so SLAM maps the track

The planner can only plan in areas that are already mapped (white in RViz). Choose **one** of the two options.

**Option A: keyboard**

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Keep this terminal focused. `i` forward, `u` / `o` forward-left / forward-right, `k` stop, `z` slower.

**Option B: wall following** (three nodes, one terminal each)

```bash
# controller: /scan -> /drive
ros2 run roboracer_wallfollowing wall_follow_pid_node --ros-args \
  --params-file src/roboracer_wallfollowing/config/wall_follow_params.yaml \
  -p side:=left -p use_sim_time:=true

# steering-lag compensation: /drive -> /drive_sim
ros2 run roboracer_drive_to_cmd_vel steering_lag_compensator --ros-args -p use_sim_time:=true

# /drive_sim -> /cmd_vel for Gazebo
ros2 run roboracer_drive_to_cmd_vel drive_to_cmd_vel --ros-args \
  -p use_sim_time:=true -p drive_topic:=/drive_sim
```

Do not use option A and B at the same time. Do not start `wall_follow.launch.py` here: it starts a second Gazebo.

### Plan a path in RViz

1. **2D Pose Estimate**: click a white (free) spot on the map. This is the start.
2. **2D Goal Pose**: click another white spot. This is the goal.
3. The path appears in green. Terminal 1 prints `path published: N points`.

---

## Launch options

```bash
ros2 launch roboracer_prm_planner prm_planner.launch.py --show-args
```

| Argument | Default | Description |
|---|---|---|
| `sim` | `true` | Start Gazebo + SLAM. Ignored when `map:=` is given. |
| `map` | `''` | Saved map `.yaml`. Empty = live `/map` from SLAM. |
| `world` | `roboracer_track.world` | Gazebo world file. |
| `gui` | `true` | Gazebo window. `false` = headless (faster). |
| `rviz` | `true` | Start RViz. |
| `use_sim_time` | `true` | `true` in Gazebo, `false` on the real car. |

Examples:

```bash
ros2 launch roboracer_prm_planner prm_planner.launch.py gui:=false          # no Gazebo window
ros2 launch roboracer_prm_planner prm_planner.launch.py sim:=false          # planner + RViz only
ros2 launch roboracer_prm_planner prm_planner.launch.py map:=$HOME/maps/track.yaml
```

### Using a saved map

Save the map while SLAM is running:

```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/track
```

Then plan on it without Gazebo or SLAM:

```bash
ros2 launch roboracer_prm_planner prm_planner.launch.py map:=$HOME/maps/track.yaml
```

---

## Parameters

`config/prm_params.yaml`:

| Parameter | Default | Description |
|---|---|---|
| `num_samples` | `500` | Random free points to sample. More = better paths, slower. |
| `connection_radius` | `1.0` | Max distance (m) between connected points. |
| `robot_radius` | `0.25` | Obstacles are grown by this (m), so the path keeps clear of walls. |
| `occupied_threshold` | `50` | Map cells with this value or higher (0–100) count as obstacles. Unknown cells are always blocked. |
| `map_topic` | `/map` | Input map. |
| `path_topic` | `/prm_path` | Output path. |

## Topics

| Direction | Topic | Type | Source |
|---|---|---|---|
| Subscribed | `/map` | `nav_msgs/OccupancyGrid` | SLAM or `map_server` |
| Subscribed | `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | RViz **2D Pose Estimate** (start) |
| Subscribed | `/goal_pose` | `geometry_msgs/PoseStamped` | RViz **2D Goal Pose** (goal) |
| Published | `/prm_path` | `nav_msgs/Path` | Planned path |

## Files

| File | Content |
|---|---|
| `roboracer_prm_planner/prm_core.py` | PRM algorithm, no ROS (can be tested on its own) |
| `roboracer_prm_planner/prm_planner_node.py` | ROS node: map in, path out |
| `launch/prm_planner.launch.py` | Gazebo + SLAM + RViz + planner, or planner with a saved map |
| `config/prm_params.yaml` | Planner parameters |
| `rviz/prm_planner.rviz` | RViz layout with map, scan and path |

---

## Troubleshooting

| Problem | Fix |
|---|---|
| `Package '...' not found` | The terminal is not sourced: run the three `cd` / `source` lines above. |
| The car does not move | Normal: the planner does not drive. Use teleop or wall following (terminal 2). |
| `no path found` | Start or goal is on a wall or an unknown (grey) area, or the map is too small yet. Drive more, or raise `num_samples` / `connection_radius`, or lower `robot_radius`. |
| `need a map and a start pose before a goal` | Set the start with **2D Pose Estimate** first, and wait for `map received` in terminal 1. |
| No map in RViz | SLAM has not published yet: wait a few seconds after Gazebo starts. |

## Limitations / next steps

- The start comes from RViz, not from the car's real position (TF).
- The path is not smoothed, so it has sharp corners.
- No path follower yet: the car does not drive along `/prm_path`.
- All sample pairs are checked for connections. This is fine for a few hundred samples. For thousands, use a KD-tree.
