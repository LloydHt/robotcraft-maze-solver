# Docker usage for Robotcraft Maze Solver

This project is a ROS 1 / Noetic project. Docker is used only to provide a clean and reproducible environment.

## Prerequisites

- Docker installed on the host
- Linux host with X11 support for RViz and Stage

## Build image

```bash
docker build -t robotcraft_maze:noetic .
```

## Run Basic version

```bash
./run.sh basic
```

## Run PRO version

```bash
./run.sh pro
```

## Alternative with docker-compose

```bash
docker compose up maze-basic
```

```bash
docker compose up maze-pro
```

## Notes

- The repository is mounted into the container as `/catkin_ws/src/robotcraft_maze`.
- The workspace is compiled inside the container before launching the ROS nodes.
- This project is not migrated to ROS 2; it is intended to run under ROS Noetic in Docker.
