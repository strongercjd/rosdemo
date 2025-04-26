#include "SensorProcessor.h"

SensorProcessor::SensorProcessor(ros::NodeHandle &nh) : odom_sub_(nh.subscribe("/odom", 10, &SensorProcessor::odomCallback, this)),
                                                        scan_sub_(nh.subscribe("/scan", 1, &SensorProcessor::scanCallback, this)),
                                                        tf_listener_(tf_buffer_) // 初始化tf监听器 必须保留此行以激活监听
{
}

void SensorProcessor::odomCallback(const nav_msgs::Odometry::ConstPtr &msg)
{
    try
    {
        geometry_msgs::TransformStamped transform = tf_buffer_.lookupTransform("map", "base_link", ros::Time(0));
        current_position_.x = transform.transform.translation.x;
        current_position_.y = transform.transform.translation.y;
        current_yaw = tf2::getYaw(transform.transform.rotation); // 使用正确头文件后不再报错
    }
    catch (tf2::TransformException & ex)
    {
        ROS_WARN("odomCallback:%s", ex.what());
    }
}

void SensorProcessor::scanCallback(const sensor_msgs::LaserScan::ConstPtr &msg)
{
    latest_scan_ = *msg;
}
