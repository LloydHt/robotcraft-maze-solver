# 🤖 Robotcraft Maze Solver — ROS

Autonomous maze solving robot using ROS and Stage Simulator, developed during an internship as part of the [RobotCraft](http://robotcraft.ingeniarius.pt) robotics program.

Two solvers were implemented with increasing complexity:

---

## 📽️ Demo

| BASIC Solver | PRO Solver |
|---|---|
| Wall-following state machine | BFS pathfinding on occupancy grid |

> Videos available in `maze_basic.mp4` and `maze_pro.mp4`

---

## 🧠 Algorithms

### BASIC Solver — Reactive Wall Following
A finite state machine (FSM) with 4 states:

```
LOST → FOLLOW_WALL → TURN_TO_WALL → AVOID_OBSTACLE
```

- **LOST** — moves forward until a wall is detected
- **FOLLOW_WALL** — proportional controller (P) to maintain distance from left wall
- **TURN_TO_WALL** — turns left to find wall with timeout fallback
- **AVOID_OBSTACLE** — turns right when front obstacle detected

Features:
- Moving average filter on left sensor
- Median filter on front sensor (buffer size 5)
- Mutex-protected sensor callbacks

### PRO Solver — WPA (Wavefront Propagation Algorithm)
A map-based planner using AMCL localization:

- Loads occupancy grid map (`.pgm` + `.yaml`)
- Dilates obstacles by robot radius
- BFS pathfinding on the grid
- Follows waypoints with proportional angular control
- Local obstacle avoidance using LiDAR

---

## 🗂️ Project Structure

```
robotcraft_maze/
├── src/
│   ├── maze_BASIC_solver.cpp   # FSM wall-following
│   ├── maze_PRO_solver.cpp     # BFS + AMCL navigation
│   ├── robot_mover.cpp         # Low-level motion
│   └── robot_driver1.cpp       # Driver utilities
├── launch/
│   ├── maze_BASIC.launch       # Launch basic solver
│   ├── maze_PRO.launch         # Launch PRO solver
│   ├── move_base.launch        # Navigation stack
│   └── gmapping.launch         # SLAM mapping
├── params/
│   └── move_base/              # Costmap + planner params
├── maps_slam/                  # SLAM-generated maps (.pgm)
├── world/                      # Stage simulator worlds
└── rviz/                       # RViz configurations
```

---

## 🛠️ Prerequisites

- ROS Melodic (Ubuntu 18.04)
- Stage Simulator
- OpenCV
- yaml-cpp
- AMCL (for PRO solver)
- move_base (for PRO solver)

---

## 🚀 Installation

```bash
# Clone into your catkin workspace
cd ~/catkin_ws/src
git clone https://github.com/YOUR_USERNAME/robotcraft-maze-solver.git

# Install dependencies
rosdep install --from-paths . --ignore-src -r -y

# Build
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

---

## ▶️ Usage

### BASIC Solver
```bash
roslaunch robotcraft_maze maze_BASIC.launch
```

### PRO Solver
```bash
roslaunch robotcraft_maze maze_PRO.launch
```

### SLAM Mapping (to generate your own map)
```bash
roslaunch robotcraft_maze gmapping.launch
```

---

## 📡 ROS Topics

| Topic | Type | Description |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Robot velocity commands |
| `/base_scan_1` | `sensor_msgs/LaserScan` | Front laser sensor |
| `/base_scan_2` | `sensor_msgs/LaserScan` | Left laser sensor |
| `/base_scan_3` | `sensor_msgs/LaserScan` | Right laser sensor |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | Robot localization (PRO) |

---

## ⚙️ Parameters (BASIC Solver)

| Parameter | Default | Description |
|---|---|---|
| `linear_speed` | 0.5 m/s | Forward speed |
| `angular_speed` | 0.3 rad/s | Rotation speed |
| `front_threshold_distance` | 1.4 m | Distance to detect front obstacle |
| `critical_front_distance` | 0.2 m | Emergency stop distance |
| `wall_threshold_min` | 0.4 m | Minimum wall following distance |
| `wall_threshold_max` | 0.6 m | Maximum wall following distance |

---

## 📝 Context

Developed during an internship as part of **Task 7** of the RobotCraft robotics program.  
Base framework by David Portugal, ISR-UC.

---

## 📄 License

MIT