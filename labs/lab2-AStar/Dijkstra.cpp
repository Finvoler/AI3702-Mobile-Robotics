#include <iostream>
#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Quaternion.h>
#include "Astar.h"
#include <climits>
#include <vector>
#include <queue>
#include <chrono>

using namespace cv;
using namespace std;
using namespace std::chrono;

const long long int INF = LONG_LONG_MAX / 2;
MapParamNode MapParam; 
Mat Maptest; // 2d map 
void World2MapGrid(MapParamNode& MapParam, Point2d& src_point, Point& dst_point)
{
    Mat P_src = Mat(Vec2d(src_point.x, src_point.y), CV_64FC1);
    Mat P_dst = MapParam.Rotation.inv() * (P_src - MapParam.Translation);

    dst_point.x = round(P_dst.at<double>(0, 0));
    dst_point.y = MapParam.height - 1 - round(P_dst.at<double>(1, 0));
}
void MapGrid2world(MapParamNode& MapParam, Point& src_point, Point2d& dst_point)
{
    Mat P_src = Mat(Vec2d(src_point.x, MapParam.height - 1 - src_point.y), CV_64FC1);

    Mat P_dst = MapParam.Rotation * P_src + MapParam.Translation;

    dst_point.x = P_dst.at<double>(0, 0);
    dst_point.y = P_dst.at<double>(1, 0);
}

void MapCallback(const nav_msgs::OccupancyGrid& msg)
{

    // Get the parameters of map
    MapParam.resolution = msg.info.resolution;
    MapParam.height = msg.info.height;
    MapParam.width = msg.info.width;
    // The origin of the MapGrid is on the bottom left corner of the map
    MapParam.x = msg.info.origin.position.x;
    MapParam.y = msg.info.origin.position.y;


    // Calculate the pose of map with respect to the world of rviz
    double roll, pitch, yaw;
    geometry_msgs::Quaternion q = msg.info.origin.orientation;
    tf::Quaternion quat(q.x, q.y, q.z, q.w); // x, y, z, w
    tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
    double theta = yaw;

    //从rviz上所给定的起点和终点坐标是真实世界坐标系下的位置，需要转化为地图坐标下的表示
    //MapParam.Rotation MapParam.Translation 用于该变换
    MapParam.Rotation = Mat::zeros(2,2, CV_64FC1);
    MapParam.Rotation.at<double>(0, 0) = MapParam.resolution * cos(theta);
    MapParam.Rotation.at<double>(0, 1) = MapParam.resolution * sin(-theta);
    MapParam.Rotation.at<double>(1, 0) = MapParam.resolution * sin(theta);
    MapParam.Rotation.at<double>(1, 1) = MapParam.resolution * cos(theta);
    MapParam.Translation = Mat(Vec2d(MapParam.x, MapParam.y), CV_64FC1);

    cout<<"Map:"<<endl;
    cout<<"MapParam.height:"<<MapParam.height<<endl;
    cout<<"MapParam.width:"<<MapParam.width<<endl;

    Mat Map(MapParam.height, MapParam.width, CV_8UC1);
    Maptest= Map;
    int GridFlag;
    for(int i = 0; i < MapParam.height; i++)
    {
        for(int j = 0; j < MapParam.width; j++)
        {
            GridFlag = msg.data[i * MapParam.width + j];
            GridFlag = (GridFlag < 0) ? 100 : GridFlag; // set Unknown to 0
            Map.at<uchar>(j,MapParam.height-i-1) = 255 - round(GridFlag * 255.0 / 100.0);
        }
    }
}

void StartPointCallback(const geometry_msgs::PoseWithCovarianceStamped& msg)
{
    Point2d src_point = Point2d(msg.pose.pose.position.x, msg.pose.pose.position.y);
    World2MapGrid(MapParam, src_point, MapParam.StartPoint);
    cout<<"StartPoint:"<<MapParam.StartPoint<<endl;
}

void TargetPointtCallback(const geometry_msgs::PoseStamped& msg)
{
    Point2d src_point = Point2d(msg.pose.position.x, msg.pose.position.y);
    World2MapGrid(MapParam,src_point, MapParam.TargetPoint);
    int p =Maptest.at<uchar>(MapParam.TargetPoint.x, MapParam.TargetPoint.y);
    cout<<"flag:"<<p<<endl;
    MapGrid2world(MapParam,MapParam.TargetPoint,src_point);
    cout<<"TargetPoint world:"<<src_point<<endl;
    cout<<"TargetPoint:"<<MapParam.TargetPoint<<endl;
}
void PathGrid2world(MapParamNode& MapParam, vector<Point>& PathList, nav_msgs::Path& plan_path)
{
    for(int i=0;i<PathList.size();i++)
    {
        Point2d dst_point;
        MapGrid2world(MapParam,PathList[i], dst_point);
        geometry_msgs::PoseStamped pose_stamped;
        pose_stamped.header.stamp = ros::Time::now();
        pose_stamped.header.frame_id = "map";
        pose_stamped.pose.position.x = dst_point.x;
        pose_stamped.pose.position.y = dst_point.y;
        pose_stamped.pose.position.z = 0;
        pose_stamped.pose.orientation.w = 1.0;
        plan_path.poses.push_back(pose_stamped);
    }
}

class PathTreeNode{
    public:
        Point self;
        PathTreeNode* parent;

        PathTreeNode(Point self=Point(-1, -1), PathTreeNode* parent=nullptr){
            this->self = self;
            this->parent = parent;
        }
};

// return the 2d path
// assume the Mat data type is a 2d array
vector<Point> Dijkistra(Point start, Point target){
    vector<Point> plan_path;

    // Start timing
    auto start_time = high_resolution_clock::now();

    // Check if the start and target point is accessible
    if (Maptest.at<uchar>(start.x, start.y) == 0 || Maptest.at<uchar>(target.x, target.y) == 0) {
        ROS_WARN("Start/target point is not accessible.");
        return plan_path;
    }

    // The start is the target
    if (start == target) {
        plan_path.push_back(target);
        return plan_path;
    }

    int height = MapParam.height;
    int width = MapParam.width;

    // Initial the distance matrix, step matrix, marked matrix 
    // shortest path tree
    vector<vector<long long>> dist
        (height, vector<long long>(width, INF));
    // vector<vector<int>> step
    //     (height, vector<int>(width, -1));
    vector<vector<PathTreeNode*>> nodes
        (height, vector<PathTreeNode*>(width, nullptr));
    vector<vector<bool>> marked
        (height, vector<bool>(width, false));


    // Priority queue for Dijkstra algorithm(mini-heap)
    auto cmp = [&](const Point& a, const Point& b) 
        { return dist[a.x][a.y] > dist[b.x][b.y]; };
    priority_queue<Point, vector<Point>, decltype(cmp)> pq(cmp);

    dist[start.x][start.y] = 0;
    // step[start.x][start.y] = 0;
    nodes[start.x][start.y] = new PathTreeNode(start, nullptr);
    pq.push(start);

    // 8-connected neighborhood directions
    vector<pair<int, int>> directions = {
        {0, 1}, {1, 0}, {0, -1}, {-1, 0},
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1}
    };

    // Each iteration add one point to SPT
    bool found = false;
    while(!pq.empty()){
        Point current = pq.top();
        pq.pop();

        // Reach the target
        if (current == target){
            found = true;
            break;
        }

        // Visited before
        if (marked[current.x][current.y]) 
            continue;

        marked[current.x][current.y] = true;

        for (auto dir: directions) {
            int nx = current.x + dir.first;
            int ny = current.y + dir.second;

            // Check if the point is walkable
            if (0 <= nx && height > nx && 0 <= ny && width > ny &&
                Maptest.at<uchar>(nx, ny) == 255 && !marked[nx][ny]){
            
                // Approximate sqrt(2) as 1.4142
                long long cost = (abs(dir.first) + abs(dir.second) == 2) ? 
                    14142 : 10000; 

                if (dist[nx][ny] > dist[current.x][current.y] + cost){
                    dist[nx][ny] = dist[current.x][current.y] + cost;
                    nodes[nx][ny] = new PathTreeNode
                        (Point(nx, ny), nodes[current.x][current.y]);
                    // step[nx][ny] = step[current.x][current.y] + 1;
                    pq.push(Point(nx, ny));
                }
            }
        }
    }

    // End timing and duration
    auto stop_time = high_resolution_clock::now();
    auto duration = duration_cast<microseconds>(stop_time - start_time);

    // Reconstruct path if target was found
    if (found) {
        ROS_INFO("Path found in %.3f ms.", duration.count()/1000.0);
        int length = dist[target.x][target.y];
        ROS_INFO("Path length: %.4f.", double(length) / 10000);
        PathTreeNode* node = nodes[target.x][target.y];
        while (node != nullptr) {
            plan_path.insert(plan_path.begin(), node->self);
            node = node->parent;
        }
    }
    else
        ROS_INFO("No available path.");

    // Clean up allocated memory
    for (int i = 0; i < height; i++) {
        for (int j = 0; j < width; j++) {
            if (nodes[i][j] != nullptr) {
                delete nodes[i][j];
            }
        }
    }

    // If not able to get to the target
    // return a empty path
    return plan_path;
}

int main(int argc, char * argv[])
{
    ros::init(argc, argv, "astar");
    ros::NodeHandle n;


    geometry_msgs::PointStamped astar_step;

    // Subscribe topics
    ros::Subscriber Map_sub = n.subscribe("map", 10, MapCallback);
    ros::Subscriber StarPoint_sub = n.subscribe("initialpose", 10, StartPointCallback);
    ros::Subscriber TargetPoint_sub = n.subscribe("move_base_simple/goal", 10, TargetPointtCallback);

    // Publisher topics
    ros::Publisher path_pub = n.advertise<nav_msgs::Path>("move_base/NavfnROS/nav_path", 10);
    ros::Rate loop_rate(20);
    nav_msgs::Path plan_path;

    // Maptest, MapParam.StartPoint, MapParam.TargetPoint 
    // is the 2d expression of map, start point and target point
    Point pre_src, pre_dst;

    // Check if the initialization is done
    while(ros::ok()) {
        if (!Maptest.empty()) {
            ROS_INFO("Initialization is done.");
            break;
        }

        loop_rate.sleep();
        ros::spinOnce();
    }

    while(ros::ok())
    {
        // If the point does not change, remain the output
        if ((pre_src != MapParam.StartPoint || pre_dst != MapParam.TargetPoint)) {               
            pre_src = MapParam.StartPoint; pre_dst = MapParam.TargetPoint;

            // Clear old path
            plan_path.poses.clear();
            nav_msgs::Path empty;
            empty.header.stamp = ros::Time::now();
            empty.header.frame_id = "map";
            path_pub.publish(empty);

            // Search for the path
            ROS_INFO("Searching...");
            vector<Point> PathList = Dijkistra(MapParam.StartPoint, MapParam.TargetPoint);

            plan_path.header.stamp = ros::Time::now();
            plan_path.header.frame_id = "map";
            PathGrid2world(MapParam, PathList, plan_path);
            path_pub.publish(plan_path);
        }

        loop_rate.sleep();
        ros::spinOnce();
    }

    return 0;
}


