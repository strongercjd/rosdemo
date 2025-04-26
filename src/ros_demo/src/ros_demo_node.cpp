#include "ros/ros.h"
#include "ros/time.h"
#include <stdio.h>
#include <time.h>
#include <unistd.h>

int main(int argc, char **argv)
{
    // 初始化ROS节点
    ros::init(argc, argv, "get_time_node");
    // 创建节点句柄
    ros::NodeHandle nh;
    while (ros::ok())
    {
        // 获取当前时间
        ros::Time current_time = ros::Time::now();

        // 打印当前时间
        ROS_INFO("Current time: %f", current_time.toSec());

        sleep(1);
        ros::spinOnce();
    }

    return 0;
}