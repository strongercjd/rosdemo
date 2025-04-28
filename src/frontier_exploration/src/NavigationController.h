#pragma once
#include <vector>
#include <geometry_msgs/Point.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/LaserScan.h>
#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <move_base_msgs/MoveBaseActionGoal.h>


#include "SensorProcessor.h"
#include <atomic>
#include <thread>


class NavigationController
{
public:
    NavigationController(ros::NodeHandle &nh);
    ~NavigationController();

    typedef std::function<void()> DoneCallback;

    void sendNavigationGoal(const geometry_msgs::Point &world_target_pos,
                            std::unique_ptr<SensorProcessor> &sensor,
                            DoneCallback done_callback);

    void cancelCurrentGoal();

private:
    ros::Publisher cmd_vel_pub_;
    ros::Publisher move_base_goal_pub_;
    const double OBSTACLE_DISTANCE = 0.5;
    const double AVOID_ANGLE = M_PI / 4;

    std::thread navigation_thread_;
    std::atomic<bool> goal_active_{false};
    std::mutex sensor_mutex_;
};