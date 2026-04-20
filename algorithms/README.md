# Path Planning Algorithms

Standalone, ROS-free reference implementations of advanced path planning algorithms studied in AI3702 Mobile Robotics.

## Files

| File | Algorithm | Status |
|------|-----------|--------|
| `Dstar.cpp` | D\* Lite — incremental replanning for dynamic maps | Complete, compilable |
| `JPS.cpp`   | Jump Point Search — accelerated A\* for uniform grids | Complete, compilable |

## Algorithm Comparison

| Property | A\* | Dijkstra | D\* Lite | JPS |
|----------|-----|----------|----------|-----|
| Optimality | ✓ | ✓ | ✓ | ✓ |
| Dynamic replanning | ✗ | ✗ | ✓ | ✗ |
| Speed vs A\* | baseline | slower | ≈ A\* (first run), much faster (replan) | 10–100× faster (open maps) |
| Weighted costs | ✓ | ✓ | ✓ | ✗ (uniform only) |
| Smoothness | grid-aligned | grid-aligned | grid-aligned | grid-aligned |
| Memory | O(n) | O(n) | O(n) | O(n) |

## Quick Start

### JPS (Jump Point Search)

```bash
g++ -std=c++17 -O2 -DJPS_DEMO JPS.cpp -o jps_demo
./jps_demo
```

**When to use**: Large, open, uniform-cost grid maps where A\* is too slow.  
**When NOT to use**: Weighted terrain, non-grid graphs, maps with complex movement constraints.

**Alternatives**:
- **JPS+**: Precompute jump distances offline for even faster online queries.
- **Theta\***: Any-angle paths; smoother than JPS on the same grid.

### D\* Lite

```bash
g++ -std=c++17 -O2 -DDSTAR_DEMO Dstar.cpp -o dstar_demo
./dstar_demo
```

**When to use**: Robots navigating in partially unknown environments where obstacles are discovered during execution (e.g., LIDAR-equipped ground robots).  
**When NOT to use**: Fully known static maps (A\* is simpler and sufficient).

**Alternatives**:
- **LPA\***: Same complexity, but replans from a fixed start (no moving start support).
- **Field D\***: Sub-cell interpolation produces smoother paths — used on NASA Mars rovers.
- **ARA\* / AD\***: Anytime variants that trade optimality for speed in time-critical systems.

## Integration with ROS Navigation Stack

The actual ROS integration is in `../proj/final_ws/src/astar/`.  
Key differences from these standalone files:
- Map data comes from `nav_msgs::OccupancyGrid` via a ROS subscriber.
- World ↔ grid coordinate transforms use a rotation/translation matrix derived from the map's YAML metadata.
- The A\* implementation adds an **obstacle inflation** step (morphological dilation) and a **safety-distance penalty** in the heuristic to keep the robot away from walls.
