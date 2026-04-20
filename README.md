# AI3702 Mobile Robotics — SJTU

> Course repo for **AI3702 Mobile Robotics** at Shanghai Jiao Tong University.  
> Covers kinematics, path planning, SLAM-based navigation, and autonomous mobile robot system integration.

---

## Repository Structure

```
AI3702-Mobile-Robotics/
├── algorithms/          # Standalone C++ implementations of path planning algorithms
│   ├── JPS.cpp          # Jump Point Search (optimised A*)
│   ├── Dstar.cpp        # D* Lite (incremental replanning)
│   └── README.md        # Algorithm comparison & usage guide
│
├── labs/
│   ├── lab1-kinematics/ # Lab 1: ROS keyboard control + unicycle kinematics
│   └── lab2-AStar/      # Lab 2: A* and Dijkstra on ROS OccupancyGrid
│
├── notes/               # Hand-written LaTeX lecture notes (compiled PDFs included)
│   ├── 1_intro.pdf
│   ├── 2_locomotion.pdf
│   ├── 3_kinematic.pdf
│   └── 4.pdf
│
├── hws/                 # Homework PDFs and solutions
│
├── proj/                # Final project — Autonomous Indoor Navigation Robot
│   ├── final_ws/        # Main ROS workspace (catkin)
│   │   └── src/
│   │       ├── astar/         # Custom global planner (A* + distance field)
│   │       ├── sc_hw/         # SmartCar hardware driver (ROS control interface)
│   │       ├── sc_gazebo/     # Gazebo simulation environment (residential map)
│   │       ├── sc_msgs/       # Custom ROS message/service definitions
│   │       └── navigation/    # Tuned ROS navigation stack (move_base, AMCL)
│   ├── submission/      # Final submission package
│   └── Final/           # Gazebo world and model assets
│
└── slides/              # Lecture slides
```

---

## Final Project Highlights

See [proj/README.md](proj/README.md) for the full project description, system architecture, and resume summary.

**TL;DR**: Built an autonomous indoor navigation system for a mecanum-wheel robot in Gazebo. Custom A\* global planner with obstacle inflation and safety-distance heuristic, integrated with ROS navigation stack (AMCL + move_base + DWA local planner).

---

## Labs

### Lab 1 — Robot Kinematics & ROS Control

- Implemented keyboard-based velocity control for a differential-drive robot in ROS.
- Published `geometry_msgs/Twist` commands via topic `/turtle1/cmd_vel`.
- Verified unicycle kinematic model: linear / angular velocity ↔ wheel speed mapping.

### Lab 2 — Path Planning on Grid Maps

- Implemented **Dijkstra** and **A\*** on a live `nav_msgs/OccupancyGrid` received from ROS.
- Coordinate transforms between ROS world frame and pixel grid.
- Benchmarked both algorithms; A\* achieved ~3× speed-up on typical indoor maps.
- See [labs/lab2-AStar/submission/main.cpp](labs/lab2-AStar/submission/main.cpp).

---

## Algorithms (Standalone)

| Algorithm | File | Description |
|-----------|------|-------------|
| JPS | [algorithms/JPS.cpp](algorithms/JPS.cpp) | 10–100× faster than A\* on open uniform grids via symmetry pruning |
| D\* Lite | [algorithms/Dstar.cpp](algorithms/Dstar.cpp) | Incremental replanning: repairs only affected search-tree nodes |

Both files compile without ROS (`g++ -std=c++17 -DJPS_DEMO JPS.cpp`).

---

## Build & Run (Final Project)

### Prerequisites

- Ubuntu 18.04 / 20.04
- ROS Melodic / Noetic
- Gazebo 9+
- `sudo apt install ros-<distro>-navigation ros-<distro>-turtlebot3*`

### Build

```bash
cd proj/final_ws
catkin_make
source devel/setup.bash
```

### Launch Simulation

```bash
# Start Gazebo environment + robot
roslaunch sc_gazebo sc_gazebo.launch

# Start navigation stack (AMCL + move_base + custom A*)
roslaunch sc_gazebo demo_move_base_amcl.launch

# Start custom A* global planner node
roslaunch astar astarr.launch
```

Set a navigation goal in RViz using the **2D Nav Goal** tool.

---

## Notes

LaTeX source for lecture notes is in `notes/`. Compiled PDFs are checked in for convenience.  
Topics covered:
1. Introduction to mobile robotics
2. Locomotion mechanisms (differential drive, mecanum, omnidirectional)
3. Kinematic modelling
4. Path planning & navigation
