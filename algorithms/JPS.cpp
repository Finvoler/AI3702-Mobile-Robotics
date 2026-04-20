/**
 * Jump Point Search (JPS) — Grid Path Planning Algorithm
 *
 * JPS is an optimized variant of A* for uniform-cost grid maps. Instead of
 * expanding every neighbor, JPS identifies "jump points" — nodes guaranteed
 * to lie on an optimal path — using symmetry-breaking pruning rules.
 * This dramatically reduces the open-list size (often 10–100× faster than
 * A* on open maps) while producing the same optimal path.
 *
 * Key ideas:
 *   1. Natural neighbors  : only neighbors reachable optimally in the current
 *      direction are considered (prune redundant expansions).
 *   2. Forced neighbors   : when an obstacle blocks a natural neighbor, certain
 *      adjacent cells become "forced" and must enter the open list.
 *   3. Jump function      : recursively advance in a direction until reaching
 *      the goal, a forced-neighbor node, or a dead end.
 *
 * Limitations:
 *   - Designed for uniform-cost, 8-connected grid maps.
 *   - Not directly applicable to weighted / non-uniform cost maps or graphs.
 *   - For those scenarios prefer weighted A* or Theta* instead.
 *
 * Alternative algorithms worth considering:
 *   - JPS+  : precomputes jump distances offline for faster online queries.
 *   - Theta* / Lazy Theta* : any-angle paths on grids, smoother results.
 *   - D* Lite : incremental replanning for dynamic environments.
 *
 * Compile (standalone demo, no ROS):
 *   g++ -std=c++17 -O2 -DJPS_DEMO JPS.cpp -o jps_demo
 */

#include <algorithm>
#include <cassert>
#include <cmath>
#include <functional>
#include <iostream>
#include <queue>
#include <unordered_map>
#include <vector>

// ---------------------------------------------------------------------------
// Data types
// ---------------------------------------------------------------------------

struct Point2i {
    int x, y;
    bool operator==(const Point2i& o) const { return x == o.x && y == o.y; }
};

// Hash for unordered_map keyed by Point2i
struct Point2iHash {
    size_t operator()(const Point2i& p) const {
        return std::hash<long long>()((long long)p.x << 32 | (unsigned int)p.y);
    }
};

// ---------------------------------------------------------------------------
// JPS planner
// ---------------------------------------------------------------------------

class JPSSearch {
public:
    /**
     * @param grid  2-D boolean grid; grid[row][col] == true means passable.
     */
    explicit JPSSearch(const std::vector<std::vector<bool>>& grid)
        : grid_(grid),
          height_(static_cast<int>(grid.size())),
          width_(grid.empty() ? 0 : static_cast<int>(grid[0].size())) {}

    /**
     * Find an optimal path from start to goal.
     * Returns an empty vector when no path exists.
     *
     * Coordinates: x = column, y = row.
     */
    std::vector<Point2i> findPath(Point2i start, Point2i goal) {
        goal_ = goal;

        struct OpenNode {
            int x, y;
            double g, f;
            bool operator>(const OpenNode& o) const { return f > o.f; }
        };

        std::unordered_map<Point2i, Point2i, Point2iHash> parent;
        std::unordered_map<Point2i, double,  Point2iHash> gScore;

        auto heuristic = [&](int x, int y) -> double {
            // Octile distance — admissible heuristic for 8-connected grids
            int dx = std::abs(x - goal.x);
            int dy = std::abs(y - goal.y);
            return static_cast<double>(std::max(dx, dy)) +
                   (std::sqrt(2.0) - 1.0) * std::min(dx, dy);
        };

        std::priority_queue<OpenNode, std::vector<OpenNode>, std::greater<OpenNode>> open;

        const Point2i kInvalid{-1, -1};
        gScore[start] = 0.0;
        open.push({start.x, start.y, 0.0, heuristic(start.x, start.y)});
        parent[start] = kInvalid;

        // 8 directional offsets
        const int DX[8] = {-1,-1,-1, 0, 0, 1, 1, 1};
        const int DY[8] = {-1, 0, 1,-1, 1,-1, 0, 1};

        while (!open.empty()) {
            auto [cx, cy, cg, cf] = open.top();
            open.pop();

            Point2i cur{cx, cy};
            if (cur == goal) return reconstructPath(parent, goal);

            // Skip stale entries
            if (gScore.count(cur) && gScore[cur] < cg - 1e-9) continue;

            for (int d = 0; d < 8; ++d) {
                Point2i jp = jump(cx, cy, DX[d], DY[d]);
                if (jp.x == -1) continue;

                // Diagonal step cost = sqrt(2), straight step cost = 1
                double moveCost = std::sqrt(
                    static_cast<double>((jp.x - cx) * (jp.x - cx) +
                                        (jp.y - cy) * (jp.y - cy)));
                double ng = cg + moveCost;

                if (!gScore.count(jp) || ng < gScore[jp] - 1e-9) {
                    gScore[jp] = ng;
                    parent[jp]  = cur;
                    open.push({jp.x, jp.y, ng, ng + heuristic(jp.x, jp.y)});
                }
            }
        }
        return {};  // No path found
    }

private:
    std::vector<std::vector<bool>> grid_;
    int height_, width_;
    Point2i goal_{-1, -1};

    bool isWalkable(int x, int y) const {
        return x >= 0 && x < width_ && y >= 0 && y < height_ && grid_[y][x];
    }

    /**
     * Return true if node (x,y), when approached from direction (dx,dy),
     * has at least one forced neighbor — making (x,y) a jump point.
     *
     * A forced neighbor is a node that cannot be reached optimally without
     * passing through the current node due to an adjacent obstacle.
     */
    bool hasForcedNeighbor(int x, int y, int dx, int dy) const {
        if (std::abs(dx) + std::abs(dy) == 1) {
            // Cardinal (straight) movement
            if (dx == 0) {  // Vertical
                return ((!isWalkable(x - 1, y + dy) && isWalkable(x - 1, y)) ||
                        (!isWalkable(x + 1, y + dy) && isWalkable(x + 1, y)));
            } else {        // Horizontal
                return ((!isWalkable(x + dx, y - 1) && isWalkable(x, y - 1)) ||
                        (!isWalkable(x + dx, y + 1) && isWalkable(x, y + 1)));
            }
        } else {
            // Diagonal movement
            return ((!isWalkable(x - dx, y + dy) && isWalkable(x - dx, y)) ||
                    (!isWalkable(x + dx, y - dy) && isWalkable(x, y - dy)));
        }
    }

    /**
     * Recursively jump in direction (dx,dy) from (x,y).
     * Returns the first jump point found, or {-1,-1} if none.
     *
     * NOTE: For very large grids (> ~5 000 × 5 000) consider converting
     * this recursion to an iterative loop with an explicit stack to prevent
     * stack overflow.
     */
    Point2i jump(int x, int y, int dx, int dy) const {
        int nx = x + dx, ny = y + dy;
        if (!isWalkable(nx, ny)) return {-1, -1};

        if (nx == goal_.x && ny == goal_.y) return {nx, ny};

        if (hasForcedNeighbor(nx, ny, dx, dy)) return {nx, ny};

        // For diagonal moves, also probe the two cardinal sub-directions
        if (dx != 0 && dy != 0) {
            if (jump(nx, ny, dx, 0).x != -1) return {nx, ny};
            if (jump(nx, ny, 0, dy).x != -1) return {nx, ny};
        }

        return jump(nx, ny, dx, dy);
    }

    std::vector<Point2i> reconstructPath(
        const std::unordered_map<Point2i, Point2i, Point2iHash>& parent,
        Point2i goal) const
    {
        std::vector<Point2i> path;
        const Point2i kInvalid{-1, -1};
        for (Point2i cur = goal; !(cur == kInvalid); ) {
            path.push_back(cur);
            const Point2i& p = parent.at(cur);
            if (p == kInvalid) break;
            cur = p;
        }
        std::reverse(path.begin(), path.end());
        return path;
    }
};

// ---------------------------------------------------------------------------
// Standalone demo  (compile with -DJPS_DEMO)
// ---------------------------------------------------------------------------
#ifdef JPS_DEMO
int main() {
    // 10 × 6 grid with a vertical wall at column 4, rows 1-3
    //
    //   . . . . . . . . . .    row 0
    //   . S . . # . . . . .    row 1   (S = start, # = obstacle)
    //   . . . . # . . . . .    row 2
    //   . . . . # . . . . .    row 3
    //   . . . . . . . . . .    row 4
    //   . . . . . . . G . .    row 5   (G = goal)
    //
    const int W = 10, H = 6;
    std::vector<std::vector<bool>> grid(H, std::vector<bool>(W, true));
    grid[1][4] = grid[2][4] = grid[3][4] = false;

    JPSSearch jps(grid);
    auto path = jps.findPath({1, 1}, {7, 5});

    if (path.empty()) {
        std::cout << "No path found.\n";
    } else {
        std::cout << "Path (" << path.size() << " waypoints):\n";
        for (auto& p : path)
            std::cout << "  (" << p.x << ", " << p.y << ")\n";
    }
    return 0;
}
#endif  // JPS_DEMO
