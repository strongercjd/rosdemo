#include "FrontierExplorer.h"

FrontierExplorer::FrontierExplorer()
{
    map_manager_ = std::make_unique<MapManager>(nh_);
    visualization_ = std::make_unique<VisualizationManager>(nh_);
    navigation_ = std::make_unique<NavigationController>(nh_);

    sensor_processor_ = std::make_unique<SensorProcessor>(nh_);
}
FrontierExplorer::~FrontierExplorer()
{
    sensor_processor_.reset();
    map_manager_.reset();
    visualization_.reset();
    navigation_.reset();
}

void FrontierExplorer::mainLoop()
{
    ros::Rate rate(10);
    std::vector<geometry_msgs::Point> frontiers;
    std::vector<std::vector<geometry_msgs::Point>> filtered;
    while (ros::ok())
    {
        if (!has_goal_) // 只有无目标时才计算新目标
        {
            frontiers = frontier_detector_.detectFrontiers(map_manager_->getCurrentMap());
            filtered = frontier_detector_.filterLinearFrontiers(frontiers);
    
            if (!filtered.empty())
            {
                has_goal_ = true;
                current_goal_ = selectBestFrontier(filtered,
                                               map_manager_->getCurrentMap(),
                                               map_manager_->getResolution(),
                                               sensor_processor_->getCurrentPosition());
                // 打印最佳边界点的坐标
                ROS_INFO("Best frontier: (%f, %f)", current_goal_.x, current_goal_.y);
                // navigation_->sendNavigationGoal(current_goal_,
                //                                 map_manager_->getCurrentMap(),
                //                                 map_manager_->getResolution(),
                //                                 sensor_processor_->getCurrentYaw(),
                //                                 sensor_processor_->getCurrentPosition(),
                //                                 sensor_processor_->getLatestScan(),
                //                                 [this]() { // 添加完成回调
                //                                     has_goal_ = false;
                //                                     ROS_INFO("Goal reached, ready for next frontier");
                //                                 });
                navigation_->sendNavigationGoal(current_goal_,
                                                map_manager_->getCurrentMap(),
                                                map_manager_->getResolution(),
                                                sensor_processor_,
                                                [this]() { // 添加完成回调
                                                    has_goal_ = false;
                                                    ROS_INFO("Goal reached, ready for next frontier");
                                                });
            }
        }
        if (!filtered.empty())
        {
            //打印最佳边界点的坐标
            ROS_INFO("Best frontier: (%f, %f)", current_goal_.x, current_goal_.y);
            std::vector<geometry_msgs::Point> bast_point;
            bast_point.push_back(current_goal_);
            visualization_->visualizeFrontiers(bast_point, map_manager_->getCurrentMap(), map_manager_->getResolution(), VisualizationManager::FrontierColor::GREEN);
        }

        ros::spinOnce();
        rate.sleep();
    }
}

void FrontierExplorer::stop_robot_move(int sig)
{
    geometry_msgs::Twist cmd_vel;
    cmd_vel.linear.x = 0;
    cmd_vel.angular.z = 0;

    // 创建临时发布者
    ros::NodeHandle nh;
    ros::Publisher emergency_pub = nh.advertise<geometry_msgs::Twist>("cmd_vel", 1);
    // 打印信号处理
    ROS_INFO("SIGINT signal received, publishing emergency stop command.");

    // 循环发布直到消息送达
    for (int i = 0; i < 3; ++i)
    {
        emergency_pub.publish(cmd_vel);
        ros::spinOnce();
        ros::Duration(0.1).sleep();
    }
    ros::shutdown();
}

geometry_msgs::Point FrontierExplorer::selectBestFrontier(
    const std::vector<std::vector<geometry_msgs::Point>> &frontiers,
    const nav_msgs::OccupancyGrid &current_map_,
    const double resolution_,
    const geometry_msgs::Point &current_position)
{
    geometry_msgs::Point best_frontier;
    double min_distance = std::numeric_limits<double>::max();

    for (const auto &cluster : frontiers)
    {
        if (cluster.empty())
            continue;

        // 计算栅格坐标系中的中点
        double sum_x = 0, sum_y = 0;
        for (const auto &p : cluster)
        {
            sum_x += p.x;
            sum_y += p.y;
        }
        geometry_msgs::Point grid_midpoint;
        grid_midpoint.x = sum_x / cluster.size();
        grid_midpoint.y = sum_y / cluster.size();

        // 转换到地图坐标系用于距离计算
        double map_x = current_map_.info.origin.position.x + (grid_midpoint.x + 0.5) * resolution_;
        double map_y = current_map_.info.origin.position.y + (grid_midpoint.y + 0.5) * resolution_;

        double dx = map_x - current_position.x;
        double dy = map_y - current_position.y;
        double distance = std::hypot(dx, dy);

        if (distance < min_distance)
        {
            min_distance = distance;
            // 直接存储栅格坐标
            best_frontier = grid_midpoint;
        }
    }

    return best_frontier;
}
