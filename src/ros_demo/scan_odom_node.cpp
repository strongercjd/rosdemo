#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Header.h>
#include <cmath>
#include <nav_msgs/Odometry.h>
#include <tf/transform_broadcaster.h>

void publishCircleLaserScan(const ros::Publisher &pub)
{
    // 构建LaserScan消息
    sensor_msgs::LaserScan scan_msg;

    // 填充消息头
    scan_msg.header.stamp = ros::Time::now();
    scan_msg.header.frame_id = "laser_link";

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
double x = 0.0;
double y = 0.0;
double th = 0.0;

double vx = 0.1;
double vy = -0.1;
double vth = 0.1; // 半径

ros::Time current_time, last_time;
void publishOdom(const ros::Publisher &pub)
{
    geometry_msgs::Quaternion odom_quat = tf::createQuaternionMsgFromYaw(th);

    // 填充Odometry消息
    nav_msgs::Odometry odom;
    odom.header.stamp = current_time;
    odom.header.frame_id = "odom_link";

    // 设置位置
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.position.z = 0.0;
    odom.pose.pose.orientation = odom_quat;

    // 设置速度
    odom.child_frame_id = "base_link";
    odom.twist.twist.linear.x = vx;
    odom.twist.twist.linear.y = vy;
    odom.twist.twist.angular.z = vth;

    // 发布Odometry消息
    pub.publish(odom);

    last_time = current_time;
}

void publishTransform(tf::TransformBroadcaster &tf_broadcaster,
                      const std::string &parent_frame_id,
                      const std::string &child_frame_id,
                      const geometry_msgs::TransformStamped &transform)
{
    // 创建一个TransformStamped消息
    geometry_msgs::TransformStamped tf_stamped;
    tf_stamped.header.stamp = ros::Time::now(); // 当前时间
    tf_stamped.header.frame_id = parent_frame_id;
    tf_stamped.child_frame_id = child_frame_id;

    // 复制Transform到TransformStamped
    tf_stamped.transform.translation.x = transform.transform.translation.x;
    tf_stamped.transform.translation.y = transform.transform.translation.y;
    tf_stamped.transform.translation.z = transform.transform.translation.z;
    tf_stamped.transform.rotation = transform.transform.rotation;
    // 发布TF转换
    tf_broadcaster.sendTransform(tf_stamped);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "scan_odom_publisher");
    ros::NodeHandle nh;
    ros::Publisher scan_pub = nh.advertise<sensor_msgs::LaserScan>("laser_scan", 1);
    ros::Publisher odom_pub = nh.advertise<nav_msgs::Odometry>("odom", 50);
    tf::TransformBroadcaster odom_broadcaster;

    last_time = ros::Time::now();

    ros::Rate rate(1); // 发布频率为10Hz
    while (ros::ok())
    {

        current_time = ros::Time::now();
        // 根据设置的速度更新里程信息
        double dt = (current_time - last_time).toSec();
        double delta_x = (vx * cos(th) - vy * sin(th)) * dt;
        double delta_y = (vx * sin(th) + vy * cos(th)) * dt;
        double delta_th = vth * dt;

        x += delta_x;
        y += delta_y;
        th += delta_th;

        publishCircleLaserScan(scan_pub);
        publishOdom(odom_pub);

        geometry_msgs::Quaternion tf_quat = tf::createQuaternionMsgFromYaw(-th);

        geometry_msgs::TransformStamped tf_trans;
        tf_trans.transform.translation.x = x;
        tf_trans.transform.translation.y = y;
        tf_trans.transform.translation.z = 0.0;
        tf_trans.transform.rotation = tf_quat;

        publishTransform(odom_broadcaster, "odom_link", "base_link", tf_trans);

        tf_quat = tf::createQuaternionMsgFromYaw(0);
        tf_trans.transform.translation.x = 0;
        tf_trans.transform.translation.y = 0;
        tf_trans.transform.translation.z = 0.0;
        tf_trans.transform.rotation = tf_quat;

        publishTransform(odom_broadcaster, "base_link", "laser_link", tf_trans);

        rate.sleep();
        ros::spinOnce();
    }

    return 0;
}