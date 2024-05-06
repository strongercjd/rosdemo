#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Header.h>
#include <cmath>

#include <tf/transform_broadcaster.h>

void publishCircleLaserScan(const ros::Publisher &pub)
{
    // 构建LaserScan消息
    sensor_msgs::LaserScan scan_msg;

    // 填充消息头
    scan_msg.header.stamp = ros::Time::now();
    scan_msg.header.frame_id = "laser_frame";

    // 设置扫描参数
    scan_msg.angle_min = -M_PI / 2.0;        // 扫描起始角度（弧度）
    scan_msg.angle_max = M_PI / 2.0;         // 扫描结束角度（弧度）
    scan_msg.angle_increment = M_PI / 180.0; // 角度分辨率（弧度/测量点）
    scan_msg.time_increment = 0.1 / 10.0;    // 时间增量，假设扫描频率为10Hz
    scan_msg.scan_time = 0.1;                // 完成一次扫描所需时间（秒）
    scan_msg.range_min = 0.0;                // 最小检测距离
    scan_msg.range_max = 10.0;               // 最大检测距离

    // 假设一个简单的圆形扫描数据，仅用于演示
    const int num_readings = 180;              // 180个数据点，模拟半圈扫描
    scan_msg.ranges.resize(num_readings);      // 初始化ranges数组
    scan_msg.intensities.resize(num_readings); // 初始化intensities数组
    for (int i = 0; i < num_readings; ++i)
    {
        // 假设所有测量的距离为最大值，强度为1（仅示例）
        // scan_msg.ranges[i] = scan_msg.range_max;
        scan_msg.ranges[i] = 1.0;
        scan_msg.intensities[i] = 1.0;
    }
    // 发布点云数据
    pub.publish(scan_msg);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "laser_scan_publisher");
    ros::NodeHandle nh;
    ros::Publisher pub = nh.advertise<sensor_msgs::LaserScan>("laser_scan", 1);
    tf::TransformBroadcaster odom_broadcaster;

    ros::Rate rate(1); // 发布频率为10Hz
    while (ros::ok())
    {
        publishCircleLaserScan(pub);

        ros::Time current_time;
        current_time = ros::Time::now();
        geometry_msgs::Quaternion odom_quat = tf::createQuaternionMsgFromYaw(0);

        // 创建一个TransformStamped消息，通过 tf发布从“ laser_frame ”到“base_link”的转换
        geometry_msgs::TransformStamped odom_trans;
        odom_trans.header.stamp = current_time;
        odom_trans.header.frame_id = "laser_frame";
        odom_trans.child_frame_id = "base_link";

        odom_trans.transform.translation.x = 0;
        odom_trans.transform.translation.y = 0;
        odom_trans.transform.translation.z = 0.0;
        odom_trans.transform.rotation = odom_quat;

        odom_broadcaster.sendTransform(odom_trans);
        std::cout << "sleep start" << std::endl;
        rate.sleep();
        ros::spinOnce();
    }

    return 0;
}