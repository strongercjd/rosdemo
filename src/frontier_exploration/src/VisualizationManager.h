#pragma once

#include <ros/ros.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseStamped.h>
#include <unordered_map>

class VisualizationManager
{
public:
    enum class FrontierColor
    {
        RED,
        ORANGE,
        YELLOW,
        GREEN,
        BLUE,
        INDIGO,
        VIOLET,
        RANDOM
    };

    VisualizationManager(ros::NodeHandle &nh);

    void visualizeFrontiers(const std::vector<geometry_msgs::Point> &frontiers,
                            const nav_msgs::OccupancyGrid &CurrentMap,
                            const double resolution_,
                            FrontierColor color = FrontierColor::RANDOM);
    

private:
    ros::Publisher marker_pub_;
    std::unordered_map<FrontierColor, std::vector<float>> color_map_;
};