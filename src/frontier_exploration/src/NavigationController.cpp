#include "NavigationController.h"

NavigationController::NavigationController(ros::NodeHandle &nh) : cmd_vel_pub_(nh.advertise<geometry_msgs::Twist>("cmd_vel", 10))
{
    move_base_goal_pub_ = nh.advertise<move_base_msgs::MoveBaseActionGoal>("move_base/goal", 10);
}
NavigationController::~NavigationController()
{
    cancelCurrentGoal();
}
void NavigationController::cancelCurrentGoal()
{
    if (goal_active_)
    {
        goal_active_ = false;
        if (navigation_thread_.joinable()) // 如果线程正在运行，则等待其结束
        {
            navigation_thread_.join(); // 等待线程结束
        }
        // 发送停止指令
        geometry_msgs::Twist stop_cmd;
        stop_cmd.linear.x = 0.0;
        stop_cmd.angular.y = 0.0;
        stop_cmd.angular.z = 0.0;
        cmd_vel_pub_.publish(stop_cmd);
    }
}
void NavigationController::sendNavigationGoal(const geometry_msgs::Point &world_target_pos,
                                              std::unique_ptr<SensorProcessor> &sensor,
                                              DoneCallback done_callback)
{

    if (goal_active_)
    {
        cancelCurrentGoal();
    }

    goal_active_ = true;
    navigation_thread_ = std::thread([=, &sensor]()
                                     {
        while (ros::ok() && goal_active_)
        {
            std::lock_guard<std::mutex> lock(sensor_mutex_);

            double current_yaw;
            geometry_msgs::Point world_current_pos;
            sensor_msgs::LaserScan scan;
            bool obstacle_detected = false;
            double avoid_steer = 0.0;
            ros::Rate rate(10); // 10Hz 控制频率
            geometry_msgs::Twist cmd_vel;

            current_yaw = sensor->getCurrentYaw();
            world_current_pos = sensor->getCurrentPosition();
            scan = sensor->getLatestScan();

            // 计算位置差
            double world_dx = world_target_pos.x - world_current_pos.x;
            double world_dy = world_target_pos.y - world_current_pos.y;
            double distance = sqrt(world_dx * world_dx + world_dy * world_dy);

            // 到达目标点
            if (distance < 0.1)
            {
                cmd_vel.linear.x = 0;
                cmd_vel.linear.y = 0;
                cmd_vel.angular.z = 0;
                cmd_vel_pub_.publish(cmd_vel);
                ROS_INFO("Reached target position!");
                done_callback();
                return;
            }

            // 计算目标朝向
            double target_yaw = atan2(world_dy, world_dx);
            // 打印当前位置和目标位置
            ROS_INFO("Current position: (%.2f, %.2f) yaw:%0.2f", world_current_pos.x, world_current_pos.y, current_yaw);
            ROS_INFO("Target position: (%.2f, %.2f) yaw:%0.2f", world_target_pos.x, world_target_pos.y, target_yaw);

            double angle_diff = target_yaw - current_yaw;

            // 角度修正（保持-π~π范围）
            if (angle_diff > M_PI)
                angle_diff -= 2 * M_PI;
            else if (angle_diff < -M_PI)
                angle_diff += 2 * M_PI;

            if (!scan.ranges.empty())
            {
                // 检测前方障碍物
                int mid_index = scan.ranges.size() / 2;
                int check_range = static_cast<int>(AVOID_ANGLE / scan.angle_increment);

                double min_distance = std::numeric_limits<double>::max();
                for (int i = mid_index - check_range; i <= mid_index + check_range; ++i)
                {
                    if (i >= 0 && i < scan.ranges.size())
                    {
                        double dist = scan.ranges[i];
                        if (dist < OBSTACLE_DISTANCE && dist > scan.range_min)
                        {
                            obstacle_detected = true;
                            // 计算避障方向（左侧障碍向右转，右侧障碍向左转）
                            double angle = scan.angle_min + i * scan.angle_increment;
                            avoid_steer += (angle > 0) ? -1.0 : 1.0;
                        }
                    }
                }
            }

            if (obstacle_detected)
            {
                // 避障模式
                cmd_vel.linear.x = 0.2;                // 降低前进速度
                cmd_vel.angular.z = avoid_steer * 1.0; // 加强转向
                ROS_WARN("Obstacle detected! Avoiding...");
            }
            else
            {
                // 打印angle_diff
                ROS_INFO("distance:%.2f angle_diff: %.2f ", distance, angle_diff);

                if (fabs(angle_diff) > 0.1)
                { // 先转向
                    cmd_vel.linear.x = 0;
                    cmd_vel.angular.z = (angle_diff > 0) ? 0.5 : -0.5;
                }
                else
                {                                         // 直行
                    cmd_vel.linear.x = 0.5 * distance;    // 距离越近速度越小
                    cmd_vel.angular.z = 0.3 * angle_diff; // 持续微调方向
                }
            }

            if (cmd_vel.linear.x > 0.5)
            {
                cmd_vel.linear.x = 0.5;
            }
            if (cmd_vel.linear.y > 0.5)
            {
                cmd_vel.linear.y = 0.5;
            }

            // 打印控制信息
            ROS_INFO("Linear Velocity: %.2f %.2f, Angular Velocity: %.2f", cmd_vel.linear.x, cmd_vel.linear.y, cmd_vel.angular.z);

            cmd_vel_pub_.publish(cmd_vel);
            rate.sleep();
            ros::spinOnce();
        } });
}
