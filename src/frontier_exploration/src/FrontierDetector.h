#pragma once
#include <vector>
#include <geometry_msgs/Point.h>
#include <nav_msgs/OccupancyGrid.h>
#include <cmath>
#include <queue>




class FrontierDetector
{
public:
    struct FrontierEvaluation
    {
        geometry_msgs::Point position;
        double distance_score;
        double information_gain;
        double safety_score;
        double total_score;
    };

    struct Params
    {
        double distance_weight = 0.4;
        double information_weight = 0.4;
        double safety_weight = 0.2;
        double safety_radius = 1.0;
        double sensor_range = 3.0;
        double min_obstacle_distance = 0.5;
    };

    std::vector<geometry_msgs::Point> detectFrontiers(const nav_msgs::OccupancyGrid &map);
    std::vector<std::vector<geometry_msgs::Point>> groupContinuousPoints(const std::vector<geometry_msgs::Point> &points, double distance_threshold);
    std::vector<std::vector<geometry_msgs::Point>> filterLinearFrontiers(const std::vector<geometry_msgs::Point> &frontiers);
    bool fitLineRANSAC(const std::vector<geometry_msgs::Point> &points, std::vector<geometry_msgs::Point> &inliers);
    
};

