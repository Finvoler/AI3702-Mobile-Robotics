# Autonomous Indoor Navigation Robot — Final Project

> **Course**: AI3702 Mobile Robotics, Shanghai Jiao Tong University  
> **Platform**: Mecanum-wheel SmartCar + Gazebo simulation  
> **Stack**: ROS Melodic · C++14 · OpenCV · Gazebo 9 · AMCL · move_base

---

## Project Summary (Resume Version)

**Designed and implemented a full-stack autonomous indoor navigation system** for a mecanum-wheel robot operating in a simulated residential environment. Key contributions:

- **Custom A\* global planner** with safety-distance heuristic and obstacle inflation, replacing the default NavFn planner; achieved collision-free paths that maintain a configurable clearance from walls.
- **Distance-field penalty layer**: computed an Euclidean distance transform over the occupancy map at launch, then blended it into the A\* cost function — paths automatically "hug" the center of corridors.
- **Obstacle inflation via morphological dilation**: configurable inflation radius prevents the robot footprint from clipping obstacle edges, making plans more conservative without requiring a separate costmap layer.
- **Path caching with change detection**: the planner re-runs only when start or goal changes, avoiding redundant computation at the 40 Hz control rate.
- **Full ROS integration**: custom node subscribes to `/map`, `/initialpose`, and `/move_base/NavfnROS/Astar/target`; publishes `nav_msgs/Path` consumed by the DWA local planner.
- **Hardware-ready**: `sc_hw` serial driver bridges the ROS control interface to the physical SmartCar over UART; tested both in Gazebo and on the real robot.
- **Path visualization**: PNG snapshots of each planned path are saved to disk with start (green) / goal (orange) markers overlaid on the map — useful for debugging and demo.

---

## Pain Points Addressed

| Problem | Impact Without This Project | How This Project Solves It |
|---------|----------------------------|---------------------------|
| Default NavFn/Dijkstra planner ignores obstacle proximity | Paths often graze walls; robot bumps if odometry drifts slightly | Distance-field heuristic biases paths towards open space |
| Replanning from scratch on every goal update | High CPU usage; visible latency at 40 Hz publish rate | Change-detection cache: reuse previous path if nothing changed |
| Obstacle edges not inflated in global planner | Planned path passes through "free" cells that are physically too narrow for the robot | Morphological dilation inflates obstacles by a configurable radius before planning |
| ROS NavFn lacks tunable safety margin | No way to tune "keep N cm from walls" without modifying costmaps | `safe_dist` parameter directly controls the heuristic penalty slope |
| No path debug output | Hard to verify planner correctness during development | Automatic PNG path-visualization saves to disk after each plan |

---

## Use Cases

1. **Indoor service robots** (hotel concierge, hospital medication delivery): must navigate narrow corridors while keeping distance from walls to avoid collisions when carrying payloads.
2. **Warehouse AMRs (Autonomous Mobile Robots)**: shelf-dense environments require planners that respect robot footprint and avoid tight squeezes.
3. **Research testbed**: the clean A\* implementation with pluggable cost functions makes it easy to prototype new penalty schemes (e.g., social force avoidance, smooth-path bias).
4. **Education platform**: the codebase serves as a self-contained, well-commented example of ROS path planning for students learning navigation stacks.

---

## Innovations & Technical Highlights

### 1. Safety-Distance Heuristic

Standard A\* heuristics estimate only distance to goal. This implementation fuses goal distance with obstacle proximity:

```
h(n) = dist(n, goal) × scale(n)

scale(n) = ∞                             if n is on an obstacle
         = 1 + 10 × ((safe_dist - d)/safe_dist)²   if d < safe_dist
         = 1                             otherwise
```

This makes the planner **naturally avoid narrow gaps** without requiring explicit forbidden-zone marking.

### 2. Obstacle Inflation via Distance Transform

At map load time, a full Euclidean distance transform is computed over the occupancy grid. This provides:
- Sub-cell distance accuracy (vs. grid-only approximations).
- O(1) per-cell distance lookup at planning time.
- Reusable for both heuristic scaling and `getCost()` penalty.

### 3. Morphological Dilation (Robot Footprint Inflation)

Before planning, the obstacle mask is dilated by `inflate_radius = ceil(inflate_distance / resolution)` pixels using an elliptical structuring element. This ensures the centroid path stays at least `inflate_distance` metres from every obstacle — directly accounting for the robot's physical size.

### 4. 8-Connected Grid with Diagonal Cost Correction

All eight neighbours are considered. Diagonal moves use cost `√2 ≈ 1.414` rather than `1`, preventing the well-known "diagonal shortcut" artifact that makes A\* underestimate true path length on grid maps.

---

## System Architecture

```
                 ┌─────────────────────────────────────┐
                 │          ROS Navigation Stack        │
  /map ──────────►  MapCallback                         │
  /initialpose ──►  StartPointCallback   ┌────────────┐ │
  /target ───────►  TargetPointCallback  │  A* Planner│ │
                 │                       │ (custom)   │ │
                 │  World↔Grid transform └──────┬─────┘ │
                 │                              │ path  │
                 │  Path publisher ◄────────────┘       │
                 └─────────────────┬───────────────────┘
                                   │ nav_msgs/Path
                                   ▼
                         move_base / DWA local planner
                                   │ cmd_vel
                                   ▼
                         sc_hw (serial) → SmartCar motors
```

**Localization**: AMCL (Adaptive Monte Carlo Localization) with a pre-built static map.  
**Global planner**: Custom A\* node (this project).  
**Local planner**: DWA (Dynamic Window Approach) from ROS navigation stack.  
**Simulation**: Gazebo 9 with an AWS residential world model.

---

## Performance

| Metric | Value |
|--------|-------|
| Planning rate | 40 Hz (re-plan only on goal change) |
| Typical plan time (200×200 map) | < 5 ms |
| Obstacle clearance | Configurable (default 0.3 m) |
| Inflation radius | Configurable (default 0.3 m / map resolution) |
| Map format | `nav_msgs/OccupancyGrid` (ROS standard) |

---

## Who Benefits

| Stakeholder | Benefit |
|-------------|---------|
| **Robotics students** | Clean, commented reference implementation of A\* in a real ROS system |
| **Research groups** | Drop-in replacement for NavFn with tuneable safety margin |
| **Robot manufacturers** | Production-ready driver (`sc_hw`) for SmartCar / mecanum platforms |
| **Course instructors** | Simulation environment + documentation usable as course material |

---

## Repository Layout

```
proj/
├── final_ws/src/
│   ├── astar/                # Custom global planner
│   │   ├── include/Astar.h   # A* class with distance-field cost
│   │   ├── src/main.cpp      # ROS node: map/goal subscribers, path publisher
│   │   └── launch/
│   ├── sc_hw/                # Hardware driver (serial ↔ ROS control)
│   ├── sc_gazebo/            # Gazebo world, URDF, launch files
│   ├── sc_msgs/              # Custom message definitions
│   └── navigation/           # Tuned nav-stack configs (costmap params, etc.)
├── Final/
│   ├── gazebo7.world         # World SDF with residential furniture models
│   └── model/               # AWS RoboMaker residential model assets
└── submission/
    └── 移动机器人大作业.pptx  # Final presentation slides
```

---

## Quick Start

```bash
# 1. Build
cd proj/final_ws && catkin_make && source devel/setup.bash

# 2. Launch simulation
roslaunch sc_gazebo sc_gazebo.launch

# 3. Launch navigation (in a new terminal)
roslaunch sc_gazebo demo_move_base_amcl.launch

# 4. Launch custom A* planner (in a new terminal)
roslaunch astar astarr.launch

# 5. Open RViz and set a 2D Nav Goal
roslaunch sc_gazebo rviz.launch
```

---

## Key Dependencies

- `ros-melodic-navigation` (AMCL, move_base, costmap_2d, DWA)
- `opencv2` (distance transform, morphological operations)
- `tf` (coordinate frame transforms)
- Gazebo 9 + `gazebo_ros_pkgs`
