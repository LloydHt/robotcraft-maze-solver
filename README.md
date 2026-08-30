# Robotcraft Maze Solver

This project was developed during an internship in robotics within the RobotCraft program in Portugal. The goal was to design and implement a mobile robot able to solve a maze in simulation using ROS and the Stage simulator.

The project includes two versions with increasing complexity:

- BASIC solver: reactive wall-following behavior
- PRO solver: map-based planning with AMCL and pathfinding

---

## Project context

The work was carried out in a ROS Noetic environment and was later adapted to be run in Docker in order to make development and execution more portable and reproducible.

The original project was built around a simulation environment and several ROS nodes controlling the robot, publishing velocity commands, processing laser data, and evaluating map-based navigation.

---

## Solvers implemented

### BASIC solver

The BASIC version is a reactive controller based on a finite-state machine. It follows the left wall and reacts to obstacles by switching between motion states.

Main characteristics:

- left wall following
- obstacle avoidance
- forward movement until a wall is detected
- proportional angular correction
- filtering of sensor data

The logic is implemented in the node dedicated to the basic solver and is designed to work in a simple maze without requiring a global map.

### PRO solver

The PRO version uses a map-based approach. It loads a map in PGM/YAML format, dilates occupied cells according to the robot radius, and computes a path using a wavefront-style propagation strategy.

Main characteristics:

- AMCL localization
- map loading from YAML + PGM files
- occupancy grid processing
- path planning to target points
- waypoint following
- local obstacle avoidance

---

## Project structure

```text
robotcraft-maze-solver/
├── Dockerfile
├── docker-compose.yml
├── run.sh
├── .dockerignore
├── README.md
├── CMakeLists.txt
├── package.xml
├── launch/
│   ├── gmapping.launch
│   ├── maze_BASIC.launch
│   ├── maze_PRO.launch
│   ├── move_base.launch
│   └── teleop.launch
├── maps/
│   ├── my_map.pgm
│   └── rooms.yaml
├── maps_slam/
│   ├── maze.pgm
│   ├── maze.yaml
│   ├── maze_map.pgm
│   ├── maze_map.yaml
│   ├── my_map.pgm
│   ├── my_map.yaml
│   ├── test.pgm
│   └── test.yaml
├── params/
│   ├── move_base_params.yaml
│   └── move_base/
├── rviz/
│   ├── maze.rviz
│   └── maze_pro.rviz
├── src/
│   ├── maze_BASIC_solver.cpp
│   ├── maze_PRO_solver.cpp
│   ├── robot_driver1.cpp
│   ├── robot_mover.cpp
│   └── ...
├── world/
│   ├── robotcraft_maze.world
│   ├── robotcraft_maze_basic.world
│   ├── robotcraft2017_robot.inc
│   ├── robotcraft2018_robot.inc
│   ├── robotcraft2019_robot.inc
│   ├── rooms_robots.world
│   ├── simple_robot.inc
│   └── ...
└── README_DOCKER.md
```

---

## Requirements

- Linux
- Docker
- ROS Noetic
- X11 support for RViz and Stage visualization

This project is intended to run with ROS Noetic and is containerized with Docker to isolate the environment and avoid conflicts with ROS 2 installations on the host machine.

---

## Docker usage

The repository includes a Docker configuration and a launcher script to run either version of the solver.

### Build the image

```bash
docker build -t robotcraft_maze:noetic .
```

### Start the BASIC version

```bash
./run.sh basic
```

### Start the PRO version

```bash
./run.sh pro
```

### Alternative manual launch

```bash
xhost +local:root
docker run -it --rm \
  --name robotcraft_maze_pro \
  -e DISPLAY=$DISPLAY \
  -e QT_X11_NO_MITSHM=1 \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v $(pwd):/catkin_ws/src/robotcraft_maze \
  -w /catkin_ws \
  robotcraft_maze:noetic \
  bash -lc "source /opt/ros/noetic/setup.bash && cd /catkin_ws && catkin_make && source devel/setup.bash && roslaunch robotcraft_maze maze_PRO.launch"
```

---

## Running the project without Docker

If the environment is already configured with ROS Noetic and the required dependencies, the project can be built and launched directly:

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
roslaunch robotcraft_maze maze_BASIC.launch
```

or

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
roslaunch robotcraft_maze maze_PRO.launch
```

---

## Launch files

The main launch files are:

- maze_BASIC.launch: launches the reactive solver
- maze_PRO.launch: launches the map-based solver with localization and navigation
- gmapping.launch: enables mapping generation
- move_base.launch: navigation stack launch file

---

## Notes

This repository is a ROS 1 project and was originally developed during a robotics internship. Docker was added later to preserve compatibility with ROS Noetic while keeping the host environment independent from ROS 2 installations.

The simulator and visualization tools depend on a graphical environment. On a Linux host, X11 access must be enabled for RViz and Stage to run properly in Docker.

---

## License

MIT