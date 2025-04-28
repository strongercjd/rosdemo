#pragma once
#include <ros/ros.h>


#include "FrontierDetector.h"
#include "MapManager.h"
#include "NavigationController.h"
#include "SensorProcessor.h"
#include "VisualizationManager.h"



class FrontierExplorer
{
public:
    FrontierExplorer();
    ~FrontierExplorer();
    void mainLoop();
    static void stop_robot_move(int sig);
   
private:
    ros::NodeHandle nh_;
    FrontierDetector frontier_detector_;

    std::unique_ptr<MapManager> map_manager_;
    std::unique_ptr<VisualizationManager> visualization_;
    std::unique_ptr<NavigationController> navigation_;
    std::unique_ptr<SensorProcessor> sensor_processor_;

    bool has_goal_;
    geometry_msgs::Point grid_current_goal_; // 存储当前目标

    geometry_msgs::Point selectBestFrontier(
        const std::vector<std::vector<geometry_msgs::Point>> &frontiers,
        const nav_msgs::OccupancyGrid &current_map_,
        const double resolution_,
        const geometry_msgs::Point &current_position);
    
};