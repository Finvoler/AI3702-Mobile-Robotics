#ifndef ASTAR_H
#define ASTAR_H

#include <iostream>
#include <opencv2/opencv.hpp>
#include <cmath>
#include <nav_msgs/OccupancyGrid.h>
#include <tf/tf.h>
#include <queue>
#include <vector>
#include <algorithm>

using namespace std;
using namespace cv;

struct MapParamNode {
    Point StartPoint = Point(-1, -1);
    Point TargetPoint = Point(-1, -1);
    Mat Rotation;
    Mat Translation;
    double resolution;
    int height;
    int width;
    int x;
    int y;
};

class Astar {
public:
    struct Node {
        Point pos;
        double g;  
        double h;  
        Node* parent;
        
        Node(Point p, double g_, double h_, Node* parent_ = nullptr) : 
            pos(p), g(g_), h(h_), parent(parent_) {}
            
        double f() const { return g + h; }
    };

    Astar(const Mat& map, double resolution, double safe_dist) : 
        map_(map), resolution_(resolution), safe_dist_(safe_dist)
    {
        // 创建障碍物掩膜
        Mat obstacle_mask = (map_ <= 0);
        obstacle_mask.convertTo(obstacle_mask, CV_8UC1, 255);

        Mat distance_map;
        cv::distanceTransform(~obstacle_mask, distance_map, DIST_L2, DIST_MASK_PRECISE);
        
        // 将距离转换为物理距离（米）
        distance_map *= resolution_;
        distance_map.convertTo(distance_field_, CV_32F);

        // 设置原始障碍物区域距离为0
        distance_field_.setTo(0, obstacle_mask);
    }

    vector<Point> planPath(const Point& start, const Point& target) {
        priority_queue<Node*, vector<Node*>, CompareNode> openList;
        vector<vector<bool>> closedList(map_.cols, vector<bool>(map_.rows, false));
        vector<Point> path;

        openList.push(new Node(start, 0, heuristic(start, target)));

        while (!openList.empty()) {
            Node* current = openList.top();
            openList.pop();

            if (current->pos == target) {
                Node* p = current;
                while (p) {
                    path.push_back(p->pos);
                    p = p->parent;
                }
                reverse(path.begin(), path.end());
                break;
            }

            if (closedList[current->pos.x][current->pos.y]) {
                delete current;
                continue;
            }
            closedList[current->pos.x][current->pos.y] = true;

            for (const auto& neighbor : getNeighbors(current->pos)) {
                if (isValid(neighbor) && !closedList[neighbor.x][neighbor.y]) {
                    double move_cost = heuristic(current->pos, neighbor);
                    // double penalty = getCost(neighbor);
                    double new_g = current->g + move_cost;
                    openList.push(new Node(
                        neighbor, 
                        new_g,
                        heuristic(neighbor, target),
                        current
                    ));
                }
            }
        }

        while (!openList.empty()) {
            Node* node = openList.top();
            openList.pop();
            delete node;
        }
        // if (!path.empty()) {
        //     path = smoothWithBSpline(path);  // B样条平滑处理
        // }
        return path;
    }

private:
    Mat map_;
    Mat distance_field_;
    double safe_dist_;
    double resolution_;

    struct CompareNode {
        bool operator()(const Node* a, const Node* b) {
            return a->f() > b->f();
        }
    };

    // inline double heuristic(const Point& a, const Point& b) const {
    //     double dx = b.x - a.x;
    //     double dy = b.y - a.y;
    //     return sqrt(dx*dx + dy*dy);
    // }

    double heuristic(const Point& a, const Point& b) {
        const double base_dist = norm(b - a);
        
        double scale = 1.0;
        float dist = distance_field_.at<float>(b);
        
        if (dist <= 0) 
            scale = std::numeric_limits<double>::infinity();

        else if (dist < safe_dist_) 
            scale = scale * (1.0 + 10.0 * pow((safe_dist_ - dist)/safe_dist_, 2));
        
        return base_dist * scale;
    }

    inline double sigmoid(double x) {
        return 1.0 / (1.0 + exp(-x));
    }

    vector<Point> getNeighbors(const Point& p) const {
        vector<Point> neighbors;
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                if (dx == 0 && dy == 0) continue;
                Point np(p.x + dx, p.y + dy);
                if (isValid(np)) neighbors.push_back(np);
            }
        }
        return neighbors;
    }

    double getCost(const Point& p) {
        // 基础移动代价
        const double base_cost = 1.0;
        
        // 获取该点到最近障碍物的距离（米）
        float dist = distance_field_.at<float>(p);
        
        if (dist <= 0) {
            // 直接位于障碍物上 - 极高代价
            return std::numeric_limits<double>::infinity();
        }
        else if (dist < safe_dist_) {
            // 距离障碍物太近 - 指数增长的惩罚
            return base_cost * (1.0 + 10.0 * pow((safe_dist_ - dist)/safe_dist_, 2));
        }
        else {
            // 安全距离外 - 基础代价
            return base_cost;
        }
    }

    vector<Point> smoothWithBSpline(const vector<Point>& raw_path) const {
        if (raw_path.size() < 3) return raw_path;

        // 生成控制点（保留首尾点，插入中间控制点）
        vector<Point> control_points;
        control_points.push_back(raw_path.front());
        for (size_t i=1; i<raw_path.size()-1; i+=2) {
            control_points.push_back(raw_path[i]);
        }
        control_points.push_back(raw_path.back());

        // 三次B样条参数
        const int degree = 3;
        const int n = control_points.size() - 1;
        const int m = n + degree + 1;

        // 生成节点向量（准均匀型）
        vector<float> knots(m+1);
        for (int i=0; i<=m; ++i) {
            if (i <= degree) knots[i] = 0;
            else if (i >= m - degree) knots[i] = 1;
            else knots[i] = static_cast<float>(i - degree) / (n - degree + 1);
        }

        // 生成平滑路径
        vector<Point> smoothed;
        const float step = 0.02f;
        for (float t=knots[degree]; t<=knots[n+1]; t+=step) {
            Point p(0,0);
            for (int i=0; i<=n; ++i) {
                float basis = BSplineBasis(i, degree, t, knots);
                p.x += control_points[i].x * basis;
                p.y += control_points[i].y * basis;
            }
            smoothed.push_back(p);
        }
        return smoothed;
    }

    // B样条基函数计算
    float BSplineBasis(int i, int k, float t, const vector<float>& knots) const {
        if (k == 0) {
            return (t >= knots[i] && t < knots[i+1]) ? 1.0f : 0.0f;
        }
        
        float denom1 = knots[i+k] - knots[i];
        float term1 = (denom1 > 1e-5f) ? 
            ((t - knots[i]) / denom1) * BSplineBasis(i, k-1, t, knots) : 0;
        
        float denom2 = knots[i+k+1] - knots[i+1];
        float term2 = (denom2 > 1e-5f) ? 
            ((knots[i+k+1] - t) / denom2) * BSplineBasis(i+1, k-1, t, knots) : 0;
        
        return term1 + term2;
    }

    inline bool isValid(const Point& p) const {
        if (p.x < 0 || p.x >= map_.rows || p.y < 0 || p.y >= map_.cols)
            return false;
        if (map_.at<uchar>(p.x, p.y) == 0)
            return false;
        return true;
    }
};

#endif // ASTAR_H
