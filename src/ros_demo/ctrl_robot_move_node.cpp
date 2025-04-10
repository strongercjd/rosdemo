#include "ros/ros.h"
#include "geometry_msgs/Twist.h"

/*
控制机器人运动到正方形，正方形的边为1m，机器人的线速度为0.5m/s，角速度为0.5rad/s。 
*/

int main(int argc, char **argv)
{
    ros::init(argc, argv, "square_movement_node");
    ros::NodeHandle nh;

    // 创建速度发布器
    ros::Publisher cmd_vel_pub = nh.advertise<geometry_msgs::Twist>("cmd_vel", 10);
    geometry_msgs::Twist move_cmd;

    // 运动参数配置
    const double linear_speed = 0.5;                       // 0.5m/s
    const double angular_speed = 0.5;                      // 0.5rad/s
    const double side_duration = 2.0;                      // 边长1m / 0.5m/s = 2s
    const double turn_duration = M_PI / 2 / angular_speed; // 90度转弯时间

    ros::Rate rate(10); // 10Hz控制频率
    int stage = 0;      // 运动阶段
    ros::Time stage_start_time = ros::Time::now();

    while (ros::ok())
    {
        double elapsed = (ros::Time::now() - stage_start_time).toSec();

        switch (stage % 8)
        {
        case 0:
        case 2:
        case 4:
        case 6: // 直行阶段
            move_cmd.linear.x = linear_speed;
            move_cmd.angular.z = 0.0;
            if (elapsed > side_duration)
            {
                stage_start_time = ros::Time::now();
                stage++;
            }
            break;

        case 1:
        case 3:
        case 5:
        case 7: // 转弯阶段
            move_cmd.linear.x = 0.0;
            move_cmd.angular.z = angular_speed;
            if (elapsed > turn_duration)
            {
                stage_start_time = ros::Time::now();
                stage++;
            }
            break;
        }

        // 发布速度指令
        cmd_vel_pub.publish(move_cmd);

        // 完成4边后停止
        if (stage >= 8)
        {
            move_cmd.linear.x = 0.0;
            move_cmd.angular.z = 0.0;
            cmd_vel_pub.publish(move_cmd);
            break;
        }

        rate.sleep();
        ros::spinOnce();
    }
    return 0;
}