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

    Astar(const Mat& map, double obstacle_thresh, double resolution, double inflate_distance) : 
        map_(map), obstacle_thresh_(obstacle_thresh * 255) 
    {
        // 计算膨胀半径（像素单位）
        int inflate_radius = static_cast<int>(std::ceil(inflate_distance / resolution));
        if (inflate_radius > 0) {
            // 创建障碍物掩膜（原障碍物区域为255）
            Mat obstacle_mask = (map_ <= obstacle_thresh_);
            obstacle_mask.convertTo(obstacle_mask, CV_8UC1, 255);

            // 创建矩形结构元素
            Mat kernel = getStructuringElement(
                MORPH_ELLIPSE,
                Size(2 * inflate_radius + 1, 2 * inflate_radius + 1),
                Point(inflate_radius, inflate_radius)
            );

            // 膨胀障碍物区域
            dilate(obstacle_mask, obstacle_mask, kernel);

            // 将膨胀区域设为障碍物（像素值设为0）
            map_.setTo(0, obstacle_mask);
        }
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
                    double new_g = current->g + heuristic(current->pos, neighbor);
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
        if (!path.empty()) {
            path = smoothWithBSpline(path);  // B样条平滑处理
        }
        return path;
    }

private:
    Mat map_;
    double obstacle_thresh_;

    struct CompareNode {
        bool operator()(const Node* a, const Node* b) {
            return a->f() > b->f();
        }
    };

    inline double heuristic(const Point& a, const Point& b) const {
        double dx = b.x - a.x;
        double dy = b.y - a.y;
        return sqrt(dx*dx + dy*dy);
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
        return p.x >= 0 && p.x < map_.cols && 
               p.y >= 0 && p.y < map_.rows &&
               map_.at<uchar>(p.x, p.y) > obstacle_thresh_;
    }
};

#endif // ASTAR_H
