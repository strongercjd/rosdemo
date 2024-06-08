#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <cmath>
#include <tf/transform_broadcaster.h>
#include <nav_msgs/Odometry.h>

// double x_position = 0.0;                     // 雷达中心的X坐标.
// double y_position = 0.0;                     // 雷达中心的X坐标..
// double theta = 0.0;                          // 雷达相对于世界坐标系的角度
// const double VELOCITY = 0.5;                 // 雷达沿X轴的移动速度(m/s)

const double LOOP_RATE = 10;                 // 发布频率(Hz)
const double ANGLE_INCREMENT = M_PI / 180.0; // 角度增量，每度一个扫描点
const int NUM_RANGES = 360;                  // 扫描点数
const double RADIUS = 1.0;                   // 雷达半径

unsigned int angle_theta = 0;
/**
 * @brief 发布点云
 *
 * @param scan_pub
 * @param angle 单位：度 0-360
 *        360度点云起始角度，共显示四分之一的圆，通过不同的角度，认为点云在运行，在旋转(模拟机器在旋转)
 */
void publish_scan(ros::Publisher &scan_pub, unsigned int angle)
{
    sensor_msgs::LaserScan scan_msg;
    scan_msg.header.stamp = ros::Time::now();
    scan_msg.header.frame_id = "laser_link";
    scan_msg.angle_min = -M_PI;
    scan_msg.angle_max = M_PI;
    scan_msg.angle_increment = ANGLE_INCREMENT;
    scan_msg.time_increment = (1.0 / LOOP_RATE) / (NUM_RANGES);
    scan_msg.scan_time = 1.0 / LOOP_RATE;
    scan_msg.range_min = 0.0;
    scan_msg.range_max = 2.0 * RADIUS;
    scan_msg.ranges.resize(NUM_RANGES);

    /* 只发布四分之一扇区，并且在旋转 */
    for (int i = 0; i < NUM_RANGES; ++i)
    {
        double range = RADIUS; // 假设是完美圆形
        if (angle < 90)
        {
            if (i < angle)
            {
                scan_msg.ranges[i] = range;
            }
            else
            {
                if (i > (360 - (90 - angle)))
                {
                    scan_msg.ranges[i] = range;
                }
                else
                {
                    scan_msg.ranges[i] = 0;
                }
            }
        }
        else
        {
            {
                if ((i > angle - 90) && (i < angle))
                {
                    scan_msg.ranges[i] = range; // 直接使用半径，因为是在模拟静态雷达数据
                }
                else
                {
                    scan_msg.ranges[i] = 0;
                }
            }
        }
    }
    scan_pub.publish(scan_msg);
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

/**
 * @brief 发布odom
 *
 * @param pub odom发布器
 * @param x 坐标x
 * @param y 坐标y
 * @param yaw 角度，单位为弧度
 * @param vx x线速度
 * @param vy y线速度
 * @param vth Z线速度
 */
void publishOdom(const ros::Publisher &pub, float x, float y, double yaw, double vx, double vy, double vth)
{
    ros::Time current_time;
    current_time = ros::Time::now();
    geometry_msgs::Quaternion odom_quat = tf::createQuaternionMsgFromYaw(yaw);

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
}
ros::Time current_time, last_time;

double x = 0.0;
double y = 0.0;
double th = 0.0;

double vx = 0.1;  // x轴速度
double vy = -0.1; // y轴速度
double vth = 0.1; // 角速度

int main(int argc, char **argv)
{
    ros::init(argc, argv, "moving_laser_node");
    ros::NodeHandle nh;

    ros::Publisher scan_pub = nh.advertise<sensor_msgs::LaserScan>("scan", 10);
    ros::Publisher odom_pub = nh.advertise<nav_msgs::Odometry>("odom", 50);

    tf::TransformBroadcaster odom_broadcaster;

    ros::Rate rate(LOOP_RATE);

    last_time = ros::Time::now();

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
        last_time = current_time;

        angle_theta++;
        if (angle_theta > 360)
        {
            angle_theta = 0;
        }

        double angle_tmp;
        if (angle_theta > 180)
        {
            angle_tmp = -(double)((360 - angle_theta) * M_PI / 180);
        }
        else
        {
            angle_tmp = (double)(angle_theta * M_PI / 180);
        }
        std::cout << angle_theta << " " << angle_tmp << std::endl;
        publish_scan(scan_pub, angle_theta);
        publishOdom(odom_pub, x, y, -angle_tmp, vx, vy, vth);

        geometry_msgs::Quaternion tf_quat = tf::createQuaternionMsgFromYaw(-angle_tmp); // 雷达数据本身旋转的角度，createQuaternionMsgFromYaw入参是弧度

        geometry_msgs::TransformStamped tf_trans;
        tf_trans.transform.translation.x = x; // tf转换，这样就可以看到雷达数据在rviz中移动了
        tf_trans.transform.translation.y = y;
        tf_trans.transform.translation.z = 0.0;
        tf_trans.transform.rotation = tf_quat;

        publishTransform(odom_broadcaster, "odom_link", "base_link", tf_trans); // 发布从“ odom_link ”到“base_link”的转换

        tf_quat = tf::createQuaternionMsgFromYaw(0);
        tf_trans.transform.translation.x = 0;
        tf_trans.transform.translation.y = 0;
        tf_trans.transform.translation.z = 0.0;
        tf_trans.transform.rotation = tf_quat;
        publishTransform(odom_broadcaster, "base_link", "laser_link", tf_trans);

        ros::spinOnce();
        rate.sleep();
        // ros::Duration(0.1).sleep(); // 延时100ms
    }

    return 0;
}