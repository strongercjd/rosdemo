#include "MapManager.h"

MapManager::MapManager(ros::NodeHandle &nh) : tf_listener_(tf_buffer_)
{
    map_sub_ = nh.subscribe("/map", 1, &MapManager::mapCallback, this);
}

void MapManager::updateRobotGridPosition()
{
    try
    {
        geometry_msgs::TransformStamped transform = tf_buffer_.lookupTransform("map", "base_link", ros::Time(0));
        robot_pos_grid_.x = static_cast<int>((transform.transform.translation.x - current_map_.info.origin.position.x) / resolution_);
        robot_pos_grid_.y = static_cast<int>((transform.transform.translation.y - current_map_.info.origin.position.y) / resolution_);
    }
    catch (tf2::TransformException &ex)
    {
        ROS_WARN("Transform exception: %s", ex.what());
    }
}

void MapManager::mapCallback(const nav_msgs::OccupancyGrid::ConstPtr &msg)
{
    current_map_ = *msg;
    grid_width_ = current_map_.info.width;
    grid_height_ = current_map_.info.height;
    resolution_ = current_map_.info.resolution;

    updateRobotGridPosition();
}