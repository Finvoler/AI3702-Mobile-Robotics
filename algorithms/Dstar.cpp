/**
 * D* Lite — Incremental Heuristic Search for Dynamic Environments
 *
 * D* Lite solves the same problem as A* but in changing environments.
 * When an obstacle appears or disappears, instead of restarting the search
 * from scratch, D* Lite propagates the cost changes incrementally and repairs
 * only the parts of the search tree that are affected.
 *
 * Algorithm overview:
 *   1. Initial planning  : search backwards from GOAL to START, building a
 *      "rhs" (one-step look-ahead) cost table for every node.
 *   2. Incremental update: when edge costs change (new obstacle detected),
 *      only the nodes whose rhs values change are re-inserted into the
 *      priority queue and re-expanded.
 *   3. Key function      : each node is prioritised by
 *        k1 = min(g, rhs) + h(start, node)
 *        k2 = min(g, rhs)
 *      where g is the current cost estimate and rhs is the look-ahead cost.
 *
 * Terminology:
 *   - g(s)   : current best cost from s to GOAL (may be stale).
 *   - rhs(s) : one-step look-ahead cost (always consistent with neighbours).
 *   - Locally consistent node: g(s) == rhs(s)  →  does NOT need re-expansion.
 *   - Locally inconsistent   : g(s) != rhs(s)  →  must be in the open list.
 *
 * Complexity:
 *   - First planning  : O(n log n), same order as A*.
 *   - Each replanning : O(k log k), where k = number of affected nodes ≪ n.
 *
 * Engineering tips (production):
 *   1. Cache priorities (km offset) to avoid recomputing all heuristics after
 *      the start position moves.
 *   2. Rate-limit replanning (e.g., max 10 Hz) to avoid CPU spikes.
 *   3. Crop the search space to a local window around the robot (e.g., 5 m)
 *      when the full map is large.
 *   4. Combine with a local planner (DWA / TEB) that handles fine avoidance.
 *
 * Alternative algorithms:
 *   - LPA* (Lifelong Planning A*) : similar but replans from a fixed start.
 *   - Field D*                    : sub-cell interpolation for smoother paths.
 *   - ARA* / AD*                  : anytime variants for bounded suboptimality.
 *
 * This file is a self-contained, ROS-free reference implementation.
 * For ROS integration, replace the grid access with nav_msgs::OccupancyGrid
 * callbacks (see proj/final_ws/src/astar for a working ROS node).
 *
 * Compile (standalone, no ROS):
 *   g++ -std=c++17 -O2 -DDSTAR_DEMO Dstar.cpp -o dstar_demo
 */

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <tuple>
#include <unordered_map>
#include <vector>

// ---------------------------------------------------------------------------
// Data types
// ---------------------------------------------------------------------------

struct Point2i {
    int x, y;
    bool operator==(const Point2i& o) const { return x == o.x && y == o.y; }
};

struct Point2iHash {
    size_t operator()(const Point2i& p) const {
        return std::hash<long long>()((long long)p.x << 32 | (unsigned int)p.y);
    }
};

static constexpr double kInf = std::numeric_limits<double>::infinity();

// ---------------------------------------------------------------------------
// D* Lite planner
// ---------------------------------------------------------------------------

class DStarLite {
public:
    /**
     * @param grid  Passability grid: grid[y][x] == true means the cell is
     *              free. The planner owns a mutable copy so that updateEdge()
     *              can block cells at runtime.
     */
    DStarLite(const std::vector<std::vector<bool>>& grid,
              Point2i start, Point2i goal)
        : grid_(grid),
          height_(static_cast<int>(grid.size())),
          width_(grid.empty() ? 0 : static_cast<int>(grid[0].size())),
          start_(start), goal_(goal)
    {
        // Initialise all g and rhs values to infinity
        g_   = std::unordered_map<Point2i, double, Point2iHash>{};
        rhs_ = std::unordered_map<Point2i, double, Point2iHash>{};

        // The goal is locally consistent with rhs = 0
        rhs_[goal_] = 0.0;
        open_.push({calcKey(goal_), goal_});
    }

    /** Run (or continue) the search until the path is consistent. */
    void computeShortestPath() {
        while (!open_.empty()) {
            auto [k, u] = open_.top();

            // Check whether we can stop early
            auto [k1, k2] = k;
            auto [ks1, ks2] = calcKey(start_);
            bool startConsistent = (getRhs(start_) == getG(start_));
            if (std::tie(k1, k2) >= std::tie(ks1, ks2) && startConsistent)
                break;

            open_.pop();

            if (getG(u) > getRhs(u)) {
                // Over-consistent: propagate lower cost
                g_[u] = getRhs(u);
                for (auto& s : neighbours(u)) updateVertex(s);
            } else {
                // Under-consistent: raise cost, re-evaluate predecessors
                g_[u] = kInf;
                updateVertex(u);
                for (auto& s : neighbours(u)) updateVertex(s);
            }
        }
    }

    /**
     * Block or unblock a cell and trigger incremental replanning.
     *
     * Call this whenever the sensor detects a new obstacle or clears one.
     * After all edge updates, call computeShortestPath() again.
     *
     * @param cell     The cell whose passability changed.
     * @param passable New passability (false = obstacle).
     */
    void updateCell(Point2i cell, bool passable) {
        if (!inBounds(cell.x, cell.y)) return;
        grid_[cell.y][cell.x] = passable;

        // All edges incident on `cell` may have changed
        updateVertex(cell);
        for (auto& s : neighbours(cell)) updateVertex(s);
    }

    /**
     * Extract the planned path from start_ to goal_.
     * Returns an empty vector if no path exists.
     */
    std::vector<Point2i> extractPath() const {
        if (getG(start_) >= kInf) return {};

        std::vector<Point2i> path;
        Point2i cur = start_;
        while (!(cur == goal_)) {
            path.push_back(cur);

            // Greedily pick the neighbour with the lowest g + edge cost
            Point2i best{-1, -1};
            double bestCost = kInf;
            for (auto& s : neighbours(cur)) {
                double c = edgeCost(cur, s) + getG(s);
                if (c < bestCost) { bestCost = c; best = s; }
            }
            if (best.x == -1) return {};  // Unreachable
            cur = best;
        }
        path.push_back(goal_);
        return path;
    }

    /** Update the robot's current start position (call when robot moves). */
    void updateStart(Point2i new_start) { start_ = new_start; }

private:
    std::vector<std::vector<bool>> grid_;
    int height_, width_;
    Point2i start_, goal_;

    std::unordered_map<Point2i, double, Point2iHash> g_, rhs_;

    // Priority queue: (key=(k1,k2), node)
    using Key = std::pair<double, double>;
    using QueueEntry = std::pair<Key, Point2i>;
    struct CmpEntry {
        bool operator()(const QueueEntry& a, const QueueEntry& b) const {
            return a.first > b.first;
        }
    };
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, CmpEntry> open_;

    // ------------------------------------------------------------------
    // Helpers
    // ------------------------------------------------------------------

    bool inBounds(int x, int y) const {
        return x >= 0 && x < width_ && y >= 0 && y < height_;
    }

    bool isPassable(int x, int y) const {
        return inBounds(x, y) && grid_[y][x];
    }

    double getG(Point2i p) const {
        auto it = g_.find(p);
        return it == g_.end() ? kInf : it->second;
    }

    double getRhs(Point2i p) const {
        auto it = rhs_.find(p);
        return it == rhs_.end() ? kInf : it->second;
    }

    double heuristic(Point2i a, Point2i b) const {
        // Octile distance
        int dx = std::abs(a.x - b.x);
        int dy = std::abs(a.y - b.y);
        return static_cast<double>(std::max(dx, dy)) +
               (std::sqrt(2.0) - 1.0) * std::min(dx, dy);
    }

    double edgeCost(Point2i a, Point2i b) const {
        if (!isPassable(b.x, b.y)) return kInf;
        bool diagonal = (a.x != b.x && a.y != b.y);
        return diagonal ? std::sqrt(2.0) : 1.0;
    }

    Key calcKey(Point2i s) const {
        double minVal = std::min(getG(s), getRhs(s));
        return {minVal + heuristic(start_, s), minVal};
    }

    std::vector<Point2i> neighbours(Point2i p) const {
        static const int DX[8] = {-1,-1,-1, 0, 0, 1, 1, 1};
        static const int DY[8] = {-1, 0, 1,-1, 1,-1, 0, 1};
        std::vector<Point2i> result;
        for (int d = 0; d < 8; ++d) {
            int nx = p.x + DX[d], ny = p.y + DY[d];
            if (inBounds(nx, ny)) result.push_back({nx, ny});
        }
        return result;
    }

    void updateVertex(Point2i u) {
        if (!(u == goal_)) {
            double min_rhs = kInf;
            for (auto& s : neighbours(u))
                min_rhs = std::min(min_rhs, edgeCost(u, s) + getG(s));
            rhs_[u] = min_rhs;
        }
        if (getG(u) != getRhs(u))
            open_.push({calcKey(u), u});
    }
};

// ---------------------------------------------------------------------------
// Standalone demo  (compile with -DDSTAR_DEMO)
// ---------------------------------------------------------------------------
#ifdef DSTAR_DEMO
int main() {
    //   . . . . . . . .   row 0
    //   . S . . . . . .   row 1
    //   . . . . . . . .   row 2
    //   . . . . . . . .   row 3
    //   . . . . . . G .   row 4
    const int W = 8, H = 5;
    std::vector<std::vector<bool>> grid(H, std::vector<bool>(W, true));

    Point2i start{1, 1}, goal{6, 4};
    DStarLite planner(grid, start, goal);
    planner.computeShortestPath();

    auto path = planner.extractPath();
    std::cout << "Initial path (" << path.size() << " steps):\n";
    for (auto& p : path) std::cout << "  (" << p.x << "," << p.y << ")\n";

    // Simulate a new obstacle at (4,2) appearing while the robot is at (2,2)
    std::cout << "\nObstacle detected at (4,2)!\n";
    planner.updateStart({2, 2});
    planner.updateCell({4, 2}, false);
    planner.computeShortestPath();

    path = planner.extractPath();
    std::cout << "Replanned path (" << path.size() << " steps):\n";
    for (auto& p : path) std::cout << "  (" << p.x << "," << p.y << ")\n";

    return 0;
}
#endif  // DSTAR_DEMO
