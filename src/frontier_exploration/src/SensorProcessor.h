#pragma once    
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/LaserScan.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/utils.h>


class SensorProcessor
{
public:
    SensorProcessor(ros::NodeHandle &nh);

    void odomCallback(const nav_msgs::Odometry::ConstPtr &msg);

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr &msg);

    //getCurrentYaw
    double getCurrentYaw() const { return current_yaw; }

    const geometry_msgs::Point &getCurrentPosition() const { return current_position_; }
    const sensor_msgs::LaserScan &getLatestScan() const { return latest_scan_; }

private:
    ros::Subscriber odom_sub_;
    ros::Subscriber scan_sub_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    double current_yaw = 0.0;
    geometry_msgs::Point current_position_;
    sensor_msgs::LaserScan latest_scan_;
};
