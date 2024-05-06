#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <cmath>
#include <tf/transform_broadcaster.h>

ros::Publisher scan_pub;
double x_position = 0.0;                     // 雷达中心的X坐标.
double y_position = 0.0;                     // 雷达中心的X坐标..
double theta = 0.0; // 雷达相对于世界坐标系的角度
const double VELOCITY = 0.1;                 // 雷达沿X轴的移动速度(m/s)
const double LOOP_RATE = 10;                 // 发布频率(Hz)
const double ANGLE_INCREMENT = M_PI / 180.0; // 角度增量，每度一个扫描点
const int NUM_RANGES = 360;                  // 扫描点数
const double RADIUS = 1.0;                   // 雷达半径

void publish_scan()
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
    for (int i = 0; i < NUM_RANGES; ++i)
    {
        double range = RADIUS; // 假设是完美圆形
        scan_msg.ranges[i] = range; // 直接使用半径，因为是在模拟静态雷达数据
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
int main(int argc, char **argv)
{
    ros::init(argc, argv, "moving_laser_node");
    ros::NodeHandle nh;

    scan_pub = nh.advertise<sensor_msgs::LaserScan>("scan", 10);

    tf::TransformBroadcaster odom_broadcaster;

    ros::Rate rate(LOOP_RATE);

    while (ros::ok())
    {
        publish_scan();
        x_position += VELOCITY * ros::Duration(rate.expectedCycleTime()).toSec(); // 沿X轴移动.

        std::cout << "x_position" << x_position << std::endl;

        geometry_msgs::Quaternion tf_quat = tf::createQuaternionMsgFromYaw(0);

        geometry_msgs::TransformStamped tf_trans;
        tf_trans.transform.translation.x = x_position;//tf转换，这样就可以看到雷达数据在rviz中移动了
        tf_trans.transform.translation.y = 0;
        tf_trans.transform.translation.z = 0.0;
        tf_trans.transform.rotation = tf_quat;

        publishTransform(odom_broadcaster, "base_link", "laser_link", tf_trans); // 发布从“ laser_frame ”到“base_link”的转换

        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}