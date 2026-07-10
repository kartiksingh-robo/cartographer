# SOI Cartographer – Team Solution

Autonomous multi-robot mapping using **ROS 2 Jazzy** + **Gazebo Harmonic** on Ubuntu 24.04.

## Architecture

```
solution.launch.py
├── robot_1_controller   (robot_controller.py  robot_id:=robot_1)
├── robot_2_controller   (robot_controller.py  robot_id:=robot_2)
├── coordination_node    (coordination_node.py)
└── map_merger_node      (map_merger_node.py)
```

### Node Descriptions

| Node | Role |
|---|---|
| `robot_controller.py` (×2) | Log-odds occupancy mapping · frontier detection · reactive navigation |
| `coordination_node.py` | Greedy non-overlapping frontier assignment between robots |
| `map_merger_node.py` | FFT cross-correlation alignment + global map fusion → `/global_map` |

## Topics Used

### Inputs (per robot, read-only as per spec)
- `/robot_X/scan`  — `sensor_msgs/LaserScan`
- `/robot_X/odom`  — `nav_msgs/Odometry`

### Outputs
- `/robot_X/cmd_vel`         — `geometry_msgs/Twist`
- `/robot_X/local_map`       — `nav_msgs/OccupancyGrid`
- `/robot_X/frontiers`       — `geometry_msgs/PoseArray`
- `/robot_X/pose_estimate`   — `geometry_msgs/PoseWithCovarianceStamped`
- `/robot_X/assigned_frontier` — `geometry_msgs/PoseStamped`
- `/global_map`              — `nav_msgs/OccupancyGrid`

**No forbidden topics** (`/world/*`, `/gazebo/*`, `/model_states`) are used.

## Quick Start

### 1. Build

```bash
cd ~/cartographer_ws/cartographer
colcon build --packages-select team_solution
source install/setup.bash
```

### 2. Launch simulation (organiser infrastructure)

```bash
ros2 launch challenge_bridge competition.launch.py
```

### 3. Launch solution

```bash
ros2 launch team_solution solution.launch.py
```

### 4. Verify

```bash
# Both robots should be receiving velocity commands
ros2 topic hz /robot_1/cmd_vel
ros2 topic hz /robot_2/cmd_vel

# Global map should be publishing
ros2 topic echo /global_map --once | head -20

# TF tree
ros2 run tf2_tools view_frames --ros-args -p use_sim_time:=true

# No forbidden topics
ros2 topic list | grep -E '/world|/gazebo|/model_states'   # should be empty
```

### 5. Save the global map (for evaluation)

```bash
ros2 run nav2_map_server map_saver_cli -f ~/my_global_map \
  --ros-args -p use_sim_time:=true
```

### 6. Evaluate

```bash
python3 ~/cartographer_ws/cartographer/eval/eval.py \
  ~/cartographer_ws/cartographer/eval/training_world_2.yaml \
  ~/my_global_map.yaml
```

## Algorithm Details

### Local Mapping
- **Log-odds ray-casting** (Bresenham line) at 0.10 m/cell resolution
- NaN / Inf / out-of-range scan values filtered before update
- Dynamic map expansion (up to 60 m × 60 m)

### Frontier Exploration
- BFS from robot position through free cells
- Frontier = free cell adjacent to ≥1 unknown cell
- 4-factor score: `info_gain - travel_cost - obstacle_risk - overlap_penalty`
- Clusters nearby frontier cells to reduce noise

### Navigation
- Proportional heading controller with linear speed modulated by alignment
- Emergency stop at < 0.35 m forward obstacle; recovery spin after 2 s
- Stuck detection: if robot hasn't moved 5 cm in 6 s → recovery spin

### Map Merging
- FFT 2-D cross-correlation of binary obstacle layers
- Confidence = peak / mean; fallback to odometry alignment if < 4.0
- Vectorised numpy canvas painting; `occupied > free > unknown` merge rule
- Global map at `frame_id = "map"`, origin (−20 m, −20 m), 40 m × 40 m

## Simulation Time

Every node is launched with `use_sim_time: True`. Node constructors pass
`parameter_overrides=[{'use_sim_time': True}]` for double safety.
