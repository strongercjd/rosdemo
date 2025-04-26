#include "VisualizationManager.h"

VisualizationManager::VisualizationManager(ros::NodeHandle &nh) : marker_pub_(nh.advertise<visualization_msgs::Marker>("frontier_markers", 1))
{
    color_map_ = {
        {FrontierColor::RED, {1.0f, 0.0f, 0.0f}},
        {FrontierColor::ORANGE, {1.0f, 0.5f, 0.0f}},
        {FrontierColor::YELLOW, {1.0f, 1.0f, 0.0f}},
        {FrontierColor::GREEN, {0.0f, 1.0f, 0.0f}},
        {FrontierColor::BLUE, {0.0f, 0.0f, 1.0f}},
        {FrontierColor::INDIGO, {0.29f, 0.0f, 0.51f}},
        {FrontierColor::VIOLET, {0.5f, 0.0f, 0.5f}}};
}

void VisualizationManager::visualizeFrontiers(const std::vector<geometry_msgs::Point> &frontiers,
                                              const nav_msgs::OccupancyGrid &CurrentMap,
                                              const double resolution_,
                                              FrontierColor color)
{
    visualization_msgs::Marker marker;
    marker.header.frame_id = "map"; // 使用地图坐标系
    marker.header.stamp = ros::Time::now();
    marker.ns = "frontiers";
    marker.id = 0;
    marker.type = visualization_msgs::Marker::POINTS;
    marker.action = visualization_msgs::Marker::ADD;

    // 设置点属性
    marker.scale.x = 0.1; // 点宽度
    marker.scale.y = 0.1; // 点高度
    if (frontiers.size() == 1)
    {
        marker.scale.x = 0.3; // 点宽度
        marker.scale.y = 0.3; // 点高度
    }
    // 生成随机颜色
    if (color == FrontierColor::RANDOM)
    {
        marker.color.r = static_cast<float>(rand()) / RAND_MAX;
        marker.color.g = static_cast<float>(rand()) / RAND_MAX;
        marker.color.b = static_cast<float>(rand()) / RAND_MAX;
    }
    else
    {
        const auto &rgb = color_map_.at(color);
        marker.color.r = rgb[0];
        marker.color.g = rgb[1];
        marker.color.b = rgb[2];
    }
    marker.color.a = 1.0; // 不透明度

    // 添加所有边界点
    for (const auto &p : frontiers)
    {
        geometry_msgs::Point point;
        // 修改后的坐标转换
        point.x = CurrentMap.info.origin.position.x + (p.x + 0.5) * resolution_; // 转换到地图坐标系
        point.y = CurrentMap.info.origin.position.y + (p.y + 0.5) * resolution_;
        point.z = 0; // 假设2D地图
        marker.points.push_back(point);
    }

    marker_pub_.publish(marker);
}
