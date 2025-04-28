#pragma once
#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf/transform_broadcaster.h>
#include <nav_msgs/Odometry.h>


class MapManager
{
public:
    MapManager(ros::NodeHandle &nh);

    void updateRobotGridPosition();

    void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr &msg);

    // Getters
    const nav_msgs::OccupancyGrid &getCurrentMap() const { return current_map_; }
    const geometry_msgs::Point &getRobotGridPos() const { return robot_pos_grid_; }
    double getResolution() const { return resolution_; }

    
    geometry_msgs::Point gridToWorld(geometry_msgs::Point grid_point) const
    {
        geometry_msgs::Point world_point;
        world_point.x = current_map_.info.origin.position.x + grid_point.x * resolution_;
        world_point.y = current_map_.info.origin.position.y + grid_point.y * resolution_;
        world_point.z = 0.0;
        return world_point;
    }

private:
    ros::Subscriber map_sub_;
    nav_msgs::OccupancyGrid current_map_;
    int grid_width_ = 0;
    int grid_height_ = 0;
    double resolution_ = 0.05;
    geometry_msgs::Point robot_pos_grid_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
};
