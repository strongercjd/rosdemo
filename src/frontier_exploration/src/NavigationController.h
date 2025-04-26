#pragma once
#include <vector>
#include <geometry_msgs/Point.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/LaserScan.h>
#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <move_base_msgs/MoveBaseActionGoal.h>




class NavigationController
{
public:
    NavigationController(ros::NodeHandle &nh);

    void sendNavigationGoal(const geometry_msgs::Point &target,
                            const nav_msgs::OccupancyGrid &CurrentMap,
                            const double resolution_,
                            const double current_yaw,
                            const geometry_msgs::Point &current_pos,
                            const sensor_msgs::LaserScan &scan);
    

private:
    ros::Publisher cmd_vel_pub_;
    ros::Publisher move_base_goal_pub_;
    const double OBSTACLE_DISTANCE = 0.5;
    const double AVOID_ANGLE = M_PI / 4;
};