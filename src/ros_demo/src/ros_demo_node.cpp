#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/PointStamped.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <queue>
#include <vector>
#include <cmath>

#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h> // 必须包含此头文件
#include <nav_msgs/Odometry.h>
#include <csignal>
#include <tf2/utils.h> // 必须包含此头文件以使用tf2::getYaw()

#include <fstream> // 在文件顶部添加头文件

#include <visualization_msgs/Marker.h>

#include <unordered_map>

#include <random>
#include <algorithm>
#include <cmath>
#include <queue>
//sensor_msgs::LaserScan
#include <sensor_msgs/LaserScan.h>

class FrontierExplorer
{
public:
    FrontierExplorer() : tf_listener_(tf_buffer_), // 初始化tf监听器
                         grid_width_(0),
                         grid_height_(0),
                         resolution_(0.05),
                         exploration_radius_(3.0),
                         eval_params_(),
                         cmd_vel_pub_(nh_.advertise<geometry_msgs::Twist>("cmd_vel", 10))
    {

        // 初始化订阅者和发布者
        map_sub_ = nh_.subscribe("/map", 1, &FrontierExplorer::mapCallback, this);
        scan_sub_ = nh_.subscribe("/scan", 1, &FrontierExplorer::scanCallback, this);

        goal_pub_ = nh_.advertise<geometry_msgs::PointStamped>("exploration_goal", 10);
        move_base_goal_pub_ = nh_.advertise<move_base_msgs::MoveBaseActionGoal>("move_base/goal", 10);
        marker_pub_ = nh_.advertise<visualization_msgs::Marker>("frontier_markers", 1);
        marker_pub_filtered = nh_.advertise<visualization_msgs::Marker>("frontier_markers_filtered", 1);
        marker_pub_clusters = nh_.advertise<visualization_msgs::Marker>("frontier_markers_clusters", 1);

        odom_sub = nh_.subscribe("/odom", 10, &FrontierExplorer::odomCallback, this);
        flg = 0;
        ROS_INFO("FrontierExplorer() constructor");
        geometry_msgs::Twist cmd_vel;
        cmd_vel.linear.x = 0.0;
        cmd_vel.linear.y = 0.0;
        cmd_vel.angular.z = 0.0;
        cmd_vel_pub_.publish(cmd_vel);
    }

    ~FrontierExplorer()
    {
        geometry_msgs::Twist cmd_vel;
        cmd_vel.linear.x = 0.0;
        cmd_vel.linear.y = 0.0;
        cmd_vel.angular.z = 0.0;
        exploration_enabled_ = false;

        // 增加发布频率和次数确保消息发出
        for (int i = 0; i < 5; ++i)
        {
            cmd_vel_pub_.publish(cmd_vel);
            ros::spinOnce();            // 处理回调队列
            ros::Duration(0.1).sleep(); // 短暂延时
        }
        ROS_INFO("~FrontierExplorer() destructor");
    }

    static void sigintHandler(int sig)
    {
        geometry_msgs::Twist cmd_vel;
        cmd_vel.linear.x = 0;
        cmd_vel.angular.z = 0;
        exploration_enabled_ = false;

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
    enum class FrontierColor
    {
        RED,
        ORANGE,
        YELLOW,
        GREEN,
        BLUE,
        INDIGO,
        VIOLET,
        RANDOM
    };

    // 颜色映射表（C++11 uniform initialization）
    const std::unordered_map<FrontierColor, std::vector<float>> color_map = {
        {FrontierColor::RED, {1.0f, 0.0f, 0.0f}},
        {FrontierColor::ORANGE, {1.0f, 0.5f, 0.0f}},
        {FrontierColor::YELLOW, {1.0f, 1.0f, 0.0f}},
        {FrontierColor::GREEN, {0.0f, 1.0f, 0.0f}},
        {FrontierColor::BLUE, {0.0f, 0.0f, 1.0f}},
        {FrontierColor::INDIGO, {0.29f, 0.0f, 0.51f}},
        {FrontierColor::VIOLET, {0.5f, 0.0f, 0.5f}}};

    void visualizeFrontiers(const std::vector<geometry_msgs::Point> &frontiers, ros::Publisher &marker_pub, FrontierColor color = FrontierColor::RANDOM)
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
        // 生成随机颜色
        if (color == FrontierColor::RANDOM)
        {
            marker.color.r = static_cast<float>(rand()) / RAND_MAX;
            marker.color.g = static_cast<float>(rand()) / RAND_MAX;
            marker.color.b = static_cast<float>(rand()) / RAND_MAX;
        }
        else
        {
            const auto &rgb = color_map.at(color);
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
            point.x = current_map_.info.origin.position.x + (p.x + 0.5) * resolution_;
            point.y = current_map_.info.origin.position.y + (p.y + 0.5) * resolution_;
            point.z = 0; // 假设2D地图
            marker.points.push_back(point);
        }

        marker_pub.publish(marker);
    }

    // 在类定义中添加
    struct FrontierEvaluation
    {
        geometry_msgs::Point position;
        double distance_score;
        double information_gain;
        double safety_score;
        double total_score;
    };

    // 添加评估参数结构体
    struct EvaluationParams
    {
        double distance_weight = 0.4;
        double information_weight = 0.4;
        double safety_weight = 0.2;
        double safety_radius = 1.0;         // 米
        double sensor_range = 3.0;          // 米
        double min_obstacle_distance = 0.5; // 米
    };

    // 添加评估函数
    FrontierEvaluation evaluateFrontier(const geometry_msgs::Point &frontier)
    {
        FrontierEvaluation eval;
        eval.position = frontier;

        // 距离评估（使用A*路径长度，此处简化为欧氏距离）
        double dx = frontier.x - m_robot_pos_grid.x;
        double dy = frontier.y - m_robot_pos_grid.y;
        eval.distance_score = 1.0 / (sqrt(dx * dx + dy * dy) * resolution_ + 0.1);

        // 信息增益评估（计算前沿点周围未知区域数量）
        eval.information_gain = calculateInformationGain(frontier);

        // 安全性评估
        eval.safety_score = calculateSafetyScore(frontier);

        // 综合评分
        eval.total_score = eval_params_.distance_weight * eval.distance_score +
                           eval_params_.information_weight * eval.information_gain +
                           eval_params_.safety_weight * eval.safety_score;

        return eval;
    }

    // 添加辅助函数
    double calculateInformationGain(const geometry_msgs::Point &grid_point)
    {
        int unknown_count = 0;
        const int range_cells = static_cast<int>(eval_params_.sensor_range / resolution_);

        for (int dy = -range_cells; dy <= range_cells; ++dy)
        {
            for (int dx = -range_cells; dx <= range_cells; ++dx)
            {
                int x = grid_point.x + dx;
                int y = grid_point.y + dy;
                if (x >= 0 && x < grid_width_ && y >= 0 && y < grid_height_)
                {
                    if (current_map_.data[y * grid_width_ + x] == -1)
                    {
                        ++unknown_count;
                    }
                }
            }
        }
        return static_cast<double>(unknown_count) / (range_cells * range_cells * 4);
    }

    double calculateSafetyScore(const geometry_msgs::Point &grid_point)
    {
        const int check_radius = static_cast<int>(eval_params_.min_obstacle_distance / resolution_);

        for (int dy = -check_radius; dy <= check_radius; ++dy)
        {
            for (int dx = -check_radius; dx <= check_radius; ++dx)
            {
                int x = grid_point.x + dx;
                int y = grid_point.y + dy;
                if (x >= 0 && x < grid_width_ && y >= 0 && y < grid_height_)
                {
                    if (current_map_.data[y * grid_width_ + x] == 100)
                    { // 障碍物
                        return 0.0;
                    }
                }
            }
        }
        return 1.0;
    }

    // 添加新函数实现
    std::vector<std::vector<geometry_msgs::Point>> filterLinearFrontiers(const std::vector<geometry_msgs::Point> &frontiers)
    {
        std::vector<std::vector<geometry_msgs::Point>> filtered_frontiers;

        // Step 1: Group continuous points into clusters
        double distance_threshold = 1.5; // 调整聚类距离阈值
        std::vector<std::vector<geometry_msgs::Point>> clusters = groupContinuousPoints(frontiers, distance_threshold);

        // Step 2: Fit lines to each cluster and filter linear frontiers
        for (const auto &cluster : clusters)
        {
            if (cluster.size() < 2) // 至少需要两个点才能拟合直线
                continue;

            // Step 2.1: Fit a line to the current cluster using RANSAC
            std::vector<geometry_msgs::Point> inliers;
            if (!fitLineRANSAC(cluster, inliers))
                continue;

            // Step 2.2: Add the inliers to the filtered frontiers
            if (!inliers.empty())
            {
                //打印inliers的大小
                
                if(inliers.size() > 10)
                {
                    
                    filtered_frontiers.push_back(inliers);
                    // //只显示第1条直线
                    // if(filtered_frontiers.size() == 1)
                    // {
                    //     ROS_INFO("inliers size: %lu", inliers.size());
                    //     // 打印inliers的内容
                    //     for (const auto &p : inliers)
                    //     {
                    //         ROS_INFO("inliers: (%f, %f)", p.x, p.y);
                    //     }
                    //     visualizeFrontiers(inliers, marker_pub_filtered, FrontierColor::GREEN);
                    // }
                }
                
            }
        }

        return filtered_frontiers;
    }

    bool fitLineRANSAC(const std::vector<geometry_msgs::Point> &points, std::vector<geometry_msgs::Point> &inliers)
    {
        const int num_iterations = 200; // 增加迭代次数
        const double threshold = 0.15;  // 调整距离阈值
        const int min_inliers = 2;      // 最小内点数

        int best_inliers_count = 0;
        std::vector<bool> best_inliers_mask(points.size(), false);

        for (int i = 0; i < num_iterations; ++i)
        {
            // 随机选择两个点来拟合直线
            if (points.size() < 2)
                return false;

            int idx1 = rand() % points.size();
            int idx2 = rand() % points.size();
            while (idx2 == idx1)
                idx2 = rand() % points.size();

            const geometry_msgs::Point &p1 = points[idx1];
            const geometry_msgs::Point &p2 = points[idx2];

            // 拟合直线 y = mx + b
            double dx = p2.x - p1.x;
            double dy = p2.y - p1.y;
            double m = (dx != 0) ? dy / dx : 1e10; // 斜率
            double b = p1.y - m * p1.x;            // 截距

            // 统计内点
            std::vector<bool> inliers_mask(points.size(), false);
            int inliers_count = 0;

            for (size_t j = 0; j < points.size(); ++j)
            {
                const geometry_msgs::Point &pj = points[j];
                double distance = std::abs(m * pj.x - pj.y + b) / std::sqrt(m * m + 1);
                if (distance <= threshold)
                {
                    inliers_mask[j] = true;
                    ++inliers_count;
                }
            }

            // 更新最佳拟合结果
            if (inliers_count > best_inliers_count)
            {
                best_inliers_count = inliers_count;
                best_inliers_mask = inliers_mask;
            }
        }

        // 收集内点
        inliers.clear();
        for (size_t j = 0; j < points.size(); ++j)
        {
            if (best_inliers_mask[j])
            {
                inliers.push_back(points[j]);
            }
        }

        return inliers.size() >= min_inliers;
    }

    // 地图回调函数
    void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr &msg)
    {
        current_map_ = *msg;
        grid_width_ = current_map_.info.width;
        grid_height_ = current_map_.info.height;
        resolution_ = current_map_.info.resolution; // 地图分辨率
        // 打印地图信息
        //  ROS_INFO("Received map with dimensions %d x %d and resolution %.3f", grid_width_, grid_height_, resolution_);

        updateRobotGridPosition();
        std::vector<geometry_msgs::Point> frontiers = detectFrontiers(); // 执行边界检测
        std::vector<std::vector<geometry_msgs::Point>> filterLines = filterLinearFrontiers(frontiers);

        // ROS_INFO("frontiers size: %lu", frontiers.size());
        ROS_INFO("filterLines size: %lu", filterLines.size());

        // visualizeFrontiers(frontiers, marker_pub_, FrontierColor::RED);

        // 把filterLines放入filterfrontiers
        // std::vector<geometry_msgs::Point> filterfrontiers;
        // for (const auto &cluster : filterLines)
        // {
        //     for (const auto &point : cluster)
        //     {
        //         filterfrontiers.push_back(point);
        //     }
        // }
        // ROS_INFO("filterfrontiers size: %lu", filterfrontiers.size());
        // visualizeFrontiers(filterfrontiers, marker_pub_filtered, FrontierColor::GREEN);

        if (!filterLines.empty())
        {
            if (nh_.getParam("/exploration_enabled", exploration_enabled_) && exploration_enabled_)
            {
                // 新终端执行 单次触发  使用参数服务器
                //  rosparam set /exploration_enabled true
                geometry_msgs::Point target_grid_point = selectBestFrontier(filterLines);
                // 打印最佳前沿点的坐标
                ROS_INFO("Best frontier point: (%.2f, %.2f)", target_grid_point.x, target_grid_point.y);
                // 在地图上可视化最佳前沿点
                std::vector<geometry_msgs::Point> target_grid_point_vector;
                target_grid_point_vector.push_back(target_grid_point);
                visualizeFrontiers(target_grid_point_vector, marker_pub_filtered, FrontierColor::GREEN);

                // 导航到最佳前沿点
                ROS_INFO("Entering navigation to frontier point.");
                sendNavigationGoal(target_grid_point);
                nh_.setParam("/exploration_enabled", false); // 自动重置状态
            }
        }
    }

private:
    // 边界检测算法，边界检测功能，用于发现地图中已知区域与未知区域的交界线（frontiers），检查八邻域是否存在未知区域
    std::vector<geometry_msgs::Point> detectFrontiers()
    {
        std::vector<geometry_msgs::Point> frontiers;
        const int8_t *grid = &current_map_.data[0]; // 地图数据

        // 遍历地图中的每个单元格
        for (int y = 1; y < grid_height_ - 1; ++y)
        {
            for (int x = 1; x < grid_width_ - 1; ++x)
            {
                int index = y * grid_width_ + x;
                if (grid[index] != 0) // 空闲区域不是边界点
                    continue;
                if (grid[index] == 100) // 墙体不认为是边界点
                    continue;

                bool is_frontier = false;
                for (int dy = -1; dy <= 1; ++dy) // 使用双层循环检查当前单元格的8个相邻单元格（3x3范围，排除中心自身）
                {
                    for (int dx = -1; dx <= 1; ++dx)
                    {
                        if (dx == 0 && dy == 0)
                            continue;                                    // 跳过中心点
                        int n_index = (y + dy) * grid_width_ + (x + dx); // x轴方向偏移量：-1,0,+1
                        int nx = x + dx, ny = y + dy;

                        if (nx < 0 || nx >= grid_width_ || // 检查邻域是否超出物理边界（如墙体）
                            ny < 0 || ny >= grid_height_ ||
                            grid[n_index] == 100)
                        {
                            continue;
                        }
                        if (grid[n_index] == -1) // 判断相邻单元格是否为未知区域（-1表示未知）
                        {
                            is_frontier = true; // 发现未知邻域，标记为边界点
                            break;
                        }
                    }
                    if (is_frontier)
                        break;
                }

                // 当确认是边界点时，直接存储栅格坐标
                if (is_frontier)
                {
                    geometry_msgs::Point p;
                    // 直接使用栅格坐标（列索引和行索引）
                    p.x = x; // 列索引
                    p.y = y; // 行索引
                    frontiers.push_back(p);
                }
            }
        }
        return frontiers;
    }

    std::vector<std::vector<geometry_msgs::Point>> groupContinuousPoints(
        const std::vector<geometry_msgs::Point> &points, double distance_threshold)
    {
        std::vector<std::vector<geometry_msgs::Point>> groups;
        std::vector<bool> visited(points.size(), false);

        for (size_t i = 0; i < points.size(); ++i)
        {
            if (visited[i])
            {
                continue;
            }

            std::vector<geometry_msgs::Point> group;
            std::queue<size_t> q;
            q.push(i);
            visited[i] = true;

            while (!q.empty())
            {
                size_t current_index = q.front();
                q.pop();
                geometry_msgs::Point current_point = points[current_index];
                group.push_back(current_point);

                for (size_t j = 0; j < points.size(); ++j)
                {
                    if (visited[j])
                    {
                        continue;
                    }

                    double dx = points[j].x - current_point.x;
                    double dy = points[j].y - current_point.y;
                    double distance = std::sqrt(dx * dx + dy * dy);

                    if (distance <= distance_threshold)
                    {
                        q.push(j);
                        visited[j] = true;
                    }
                }
            }

            groups.push_back(group);
        }

        return groups;
    }
    // 可视化方法支持多颜色显示
    void visualizeClusteredFrontiers(
        const std::vector<std::vector<geometry_msgs::Point>> &clusters)
    {
        visualization_msgs::Marker marker;

        std::vector<FrontierColor> color_order = {
            FrontierColor::RED,
            FrontierColor::ORANGE,
            FrontierColor::YELLOW,
            FrontierColor::GREEN,
            FrontierColor::BLUE,
            FrontierColor::INDIGO,
            FrontierColor::VIOLET};

        marker.header.frame_id = "map";
        marker.header.stamp = ros::Time::now();
        marker.ns = "clustered_frontiers"; // 命名空间
        marker.type = visualization_msgs::Marker::POINTS;
        marker.action = visualization_msgs::Marker::ADD;
        marker.scale.x = 0.15;
        marker.scale.y = 0.15;

        int id = 0;
        size_t color_index = 0;

        // 先清除之前的 Marker
        marker.action = visualization_msgs::Marker::DELETEALL;
        marker_pub_clusters.publish(marker);

        marker.action = visualization_msgs::Marker::ADD;

        for (const auto &cluster : clusters)
        {
            marker.id = id++;
            if (color_index >= color_order.size())
            {
                color_index = 0;
            }

            const auto &rgb = color_map.at(color_order[color_index]);
            marker.color.r = rgb[0];
            marker.color.g = rgb[1];
            marker.color.b = rgb[2];
            color_index++;

            marker.color.a = 1.0;

            marker.points.clear();
            for (const auto &p : cluster)
            {
                geometry_msgs::Point point;
                point.x = current_map_.info.origin.position.x + (p.x + 0.5) * resolution_;
                point.y = current_map_.info.origin.position.y + (p.y + 0.5) * resolution_;
                point.z = 0;
                marker.points.push_back(point);
            }
            marker_pub_clusters.publish(marker);
        }
    }
    void updateRobotGridPosition()
    {
        try
        {
            geometry_msgs::TransformStamped transform =
                tf_buffer_.lookupTransform("map", "base_link",
                                           ros::Time(0), ros::Duration(1.0));
            // 转换到栅格坐标系
            m_robot_pos_grid.x = static_cast<int>((transform.transform.translation.x - current_map_.info.origin.position.x) / resolution_);
            m_robot_pos_grid.y = static_cast<int>((transform.transform.translation.y - current_map_.info.origin.position.y) / resolution_);
            m_robot_pos_grid.z = 0.0;
        }
        catch (tf2::TransformException &ex)
        {
            ROS_INFO("updateRobotGridPosition fail");
            m_robot_pos_grid.x = 0.0;
            m_robot_pos_grid.y = 0.0;
            m_robot_pos_grid.z = 0.0;
        }
    }

    // 选择最佳边界点（简单选择最近的）
    geometry_msgs::Point selectBestFrontier(const std::vector<std::vector<geometry_msgs::Point>> &frontiers)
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

    void sendNavigationGoal(geometry_msgs::Point target_grid_point, double tolerance = 0.1)
    {
        
        geometry_msgs::Twist cmd_vel;
        ros::Rate rate(10); // 10Hz 控制频率
        double target_x;
        double target_y;

        target_x = current_map_.info.origin.position.x + (target_grid_point.x + 0.5) * resolution_;// 转换到地图坐标系
        target_y = current_map_.info.origin.position.y + (target_grid_point.y + 0.5) * resolution_;

        while (ros::ok())
        {
            bool obstacle_detected = false;
            double avoid_steer = 0.0;

            if (exploration_enabled_ == false)
            {
                // 停止探索
                cmd_vel.linear.x = 0;
                cmd_vel.linear.y = 0;
                cmd_vel.angular.z = 0;
                cmd_vel_pub_.publish(cmd_vel);
                ROS_INFO("Exploration stopped.");
                return;
            }
            

            // 计算位置差
            double dx = target_x - current_position.x;
            double dy = target_y - current_position.y;
            double distance = sqrt(dx * dx + dy * dy);

            // 到达目标点
            if (distance < tolerance)
            {
                cmd_vel.linear.x = 0;
                cmd_vel.linear.y = 0;
                cmd_vel.angular.z = 0;
                cmd_vel_pub_.publish(cmd_vel);
                ROS_INFO("Reached target position!");
                return;
            }

            // 计算目标朝向
            double target_yaw = atan2(dy, dx);
            // 打印当前位置和目标位置
            ROS_INFO("Current position: (%.2f, %.2f) yaw:%0.2f", current_position.x, current_position.y, current_yaw);
            ROS_INFO("Target position: (%.2f, %.2f) yaw:%0.2f", target_x, target_y, target_yaw);

            double angle_diff = target_yaw - current_yaw;

            ROS_INFO("distance:%.2f angle_diff: %.2f ", distance, angle_diff);

            // 角度修正（保持-π~π范围）
            if (angle_diff > M_PI)
                angle_diff -= 2 * M_PI;
            else if (angle_diff < -M_PI)
                angle_diff += 2 * M_PI;

            if (!latest_scan_.ranges.empty())
            {
                // 检测前方障碍物
                int mid_index = latest_scan_.ranges.size() / 2;
                int check_range = static_cast<int>(AVOID_ANGLE / latest_scan_.angle_increment);

                double min_distance = std::numeric_limits<double>::max();
                for (int i = mid_index - check_range; i <= mid_index + check_range; ++i)
                {
                    if (i >= 0 && i < latest_scan_.ranges.size())
                    {
                        double dist = latest_scan_.ranges[i];
                        if (dist < OBSTACLE_DISTANCE && dist > latest_scan_.range_min)
                        {
                            obstacle_detected = true;
                            // 计算避障方向（左侧障碍向右转，右侧障碍向左转）
                            double angle = latest_scan_.angle_min + i * latest_scan_.angle_increment;
                            avoid_steer += (angle > 0) ? -1.0 : 1.0;
                        }
                    }
                }
            }

            if (obstacle_detected) {
                // 避障模式
                cmd_vel.linear.x = 0.2;  // 降低前进速度
                cmd_vel.angular.z = avoid_steer * 1.0;  // 加强转向
                ROS_WARN("Obstacle detected! Avoiding...");
            }else{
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
        }
    }

    // Odom回调函数
    void odomCallback(const nav_msgs::Odometry::ConstPtr &msg)
    {
        try
        {
            geometry_msgs::TransformStamped transform =
                tf_buffer_.lookupTransform("map", "base_link", ros::Time(0));
            current_position.x = transform.transform.translation.x;
            current_position.y = transform.transform.translation.y;
            current_yaw = tf2::getYaw(transform.transform.rotation); // 使用正确头文件后不再报错
        }
        catch (tf2::TransformException &ex)
        {
            ROS_WARN("odomCallback:%s", ex.what());
        }
    }

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr &msg)
    {
        latest_scan_ = *msg;
    }

    ros::NodeHandle nh_;

    ros::Subscriber map_sub_;
    ros::Publisher goal_pub_;
    ros::Subscriber odom_sub;

    nav_msgs::OccupancyGrid current_map_; // 地图数据
    int grid_width_;
    int grid_height_;
    double resolution_;
    double exploration_radius_;
    geometry_msgs::Point m_robot_pos_grid;

    ros::Publisher move_base_goal_pub_;
    ros::Publisher cmd_vel_pub_;
    ros::Publisher marker_pub_; // 可视化标记发布器
    ros::Publisher marker_pub_filtered;
    ros::Publisher marker_pub_clusters; // 可视化标记发布器

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    geometry_msgs::Point current_position;
    double current_yaw = 0.0;
    int flg;
    EvaluationParams eval_params_; // 添加成员变量

    bool exploration_enabled_ = false;

    // 添加激光雷达数据存储
    sensor_msgs::LaserScan latest_scan_;
    ros::Subscriber scan_sub_;
    const double OBSTACLE_DISTANCE = 0.5;  // 安全距离（米）
    const double AVOID_ANGLE = M_PI/4;      // 避障检测角度范围
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "frontier_exploration_node");

    FrontierExplorer explorer;
    signal(SIGINT, explorer.sigintHandler); // 注册信号处理器
    ros::spin();
    return 0;
}
