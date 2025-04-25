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

class MapManager
{
public:
    MapManager(ros::NodeHandle &nh) : tf_listener_(tf_buffer_)
    {
        map_sub_ = nh.subscribe("/map", 1, &MapManager::mapCallback, this);
    }

    void updateRobotGridPosition()
    {
        try
        {
            geometry_msgs::TransformStamped transform = tf_buffer_.lookupTransform("map", "base_link", ros::Time(0));
            robot_pos_grid_.x = static_cast<int>((transform.transform.translation.x - current_map_.info.origin.position.x) / resolution_);
            robot_pos_grid_.y = static_cast<int>((transform.transform.translation.y - current_map_.info.origin.position.y) / resolution_);
        }
        catch (tf2::TransformException &ex)
        {
            ROS_WARN("Transform exception: %s", ex.what());
        }
    }

    void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr &msg)
    {
        current_map_ = *msg;
        grid_width_ = current_map_.info.width;
        grid_height_ = current_map_.info.height;
        resolution_ = current_map_.info.resolution;

        updateRobotGridPosition();
    }

    // Getters
    const nav_msgs::OccupancyGrid &getCurrentMap() const { return current_map_; }
    const geometry_msgs::Point &getRobotGridPos() const { return robot_pos_grid_; }
    double getResolution() const { return resolution_; }

private:
    ros::Subscriber map_sub_;
    nav_msgs::OccupancyGrid current_map_;
    int grid_width_ = 0;
    int grid_height_ = 0;
    double resolution_ = 0.05;
    geometry_msgs::Point robot_pos_grid_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
};

class FrontierDetector
{
public:
    struct FrontierEvaluation
    {
        geometry_msgs::Point position;
        double distance_score;
        double information_gain;
        double safety_score;
        double total_score;
    };

    struct Params
    {
        double distance_weight = 0.4;
        double information_weight = 0.4;
        double safety_weight = 0.2;
        double safety_radius = 1.0;
        double sensor_range = 3.0;
        double min_obstacle_distance = 0.5;
    };

    std::vector<geometry_msgs::Point> detectFrontiers(const nav_msgs::OccupancyGrid &map)
    {
        std::vector<geometry_msgs::Point> frontiers;
        const int8_t *grid = &map.data[0];
        const int width = map.info.width;
        const int height = map.info.height;

        for (int y = 1; y < height - 1; ++y)
        {
            for (int x = 1; x < width - 1; ++x)
            {
                if (grid[y * width + x] != 0)
                    continue;

                bool is_frontier = false;
                for (int dy = -1; dy <= 1; ++dy)
                {
                    for (int dx = -1; dx <= 1; ++dx)
                    {
                        if (dx == 0 && dy == 0)
                            continue;
                        int nx = x + dx, ny = y + dy;
                        if (nx < 0 || nx >= width || ny < 0 || ny >= height)
                            continue;
                        if (grid[ny * width + nx] == -1)
                        {
                            is_frontier = true;
                            break;
                        }
                    }
                    if (is_frontier)
                        break;
                }

                if (is_frontier)
                {
                    geometry_msgs::Point p;
                    p.x = x;
                    p.y = y;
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
    std::vector<std::vector<geometry_msgs::Point>> filterLinearFrontiers(
        const std::vector<geometry_msgs::Point> &frontiers)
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
                // 打印inliers的大小

                if (inliers.size() > 10)
                {

                    filtered_frontiers.push_back(inliers);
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
};

class NavigationController
{
public:
    NavigationController(ros::NodeHandle &nh) : cmd_vel_pub_(nh.advertise<geometry_msgs::Twist>("cmd_vel", 10))
    {
        move_base_goal_pub_ = nh.advertise<move_base_msgs::MoveBaseActionGoal>("move_base/goal", 10);
    }

    void sendNavigationGoal(const geometry_msgs::Point &target,
                            const nav_msgs::OccupancyGrid &CurrentMap,
                            const double resolution_,
                            const double current_yaw,
                            const geometry_msgs::Point &current_pos,
                            const sensor_msgs::LaserScan &scan)
    {
        geometry_msgs::Twist cmd_vel;
        ros::Rate rate(10); // 10Hz 控制频率
        double target_x;
        double target_y;

        target_x = CurrentMap.info.origin.position.x + (target.x + 0.5) * resolution_; // 转换到地图坐标系
        target_y = CurrentMap.info.origin.position.y + (target.y + 0.5) * resolution_;

        while (ros::ok())
        {
            bool obstacle_detected = false;
            double avoid_steer = 0.0;

            // 计算位置差
            double dx = target_x - current_pos.x;
            double dy = target_y - current_pos.y;
            double distance = sqrt(dx * dx + dy * dy);

            // 到达目标点
            if (distance < 0.1)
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
            ROS_INFO("Current position: (%.2f, %.2f) yaw:%0.2f", current_pos.x, current_pos.y, current_yaw);
            ROS_INFO("Target position: (%.2f, %.2f) yaw:%0.2f", target_x, target_y, target_yaw);

            double angle_diff = target_yaw - current_yaw;

            ROS_INFO("distance:%.2f angle_diff: %.2f ", distance, angle_diff);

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

private:
    ros::Publisher cmd_vel_pub_;
    ros::Publisher move_base_goal_pub_;
    const double OBSTACLE_DISTANCE = 0.5;
    const double AVOID_ANGLE = M_PI / 4;
};

class VisualizationManager
{
public:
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

    VisualizationManager(ros::NodeHandle &nh) : marker_pub_(nh.advertise<visualization_msgs::Marker>("frontier_markers", 1))
    {
        color_map_ = {
            {FrontierColor::RED, {1.0f, 0.0f, 0.0f}},
            {FrontierColor::ORANGE, {1.0f, 0.5f, 0.0f}},
            {FrontierColor::YELLOW, {1.0f, 1.0f, 0.0f}},
            {FrontierColor::GREEN, {0.0f, 1.0f, 0.0f}},
            {FrontierColor::BLUE, {0.0f, 0.0f, 1.0f}},
            {FrontierColor::INDIGO, {0.29f, 0.0f, 0.51f}},
            {FrontierColor::VIOLET, {0.5f, 0.0f, 0.5f}}
        };
    }

    void visualizeFrontiers(const std::vector<geometry_msgs::Point> &frontiers,
                            const nav_msgs::OccupancyGrid &CurrentMap,
                            const double resolution_,
                            FrontierColor color = FrontierColor::RANDOM)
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
        if(frontiers.size()==1)
        {
            marker.scale.x = 0.3; // 点宽度
            marker.scale.y = 0.3; // 点高度
        }
        // 生成随机颜色
        if (color == FrontierColor::RANDOM)
        {
            marker.color.r = static_cast<float>(rand()) / RAND_MAX;
            marker.color.g = static_cast<float>(rand()) / RAND_MAX;
            marker.color.b = static_cast<float>(rand()) / RAND_MAX;
        }
        else
        {
            const auto &rgb = color_map_.at(color);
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
            point.x = CurrentMap.info.origin.position.x + (p.x + 0.5) * resolution_;// 转换到地图坐标系
            point.y = CurrentMap.info.origin.position.y + (p.y + 0.5) * resolution_;
            point.z = 0; // 假设2D地图
            marker.points.push_back(point);
        }

        marker_pub_.publish(marker);
    }

private:
    ros::Publisher marker_pub_;
    std::unordered_map<FrontierColor, std::vector<float>> color_map_;
};

class SensorProcessor
{
public:
    SensorProcessor(ros::NodeHandle &nh) : odom_sub_(nh.subscribe("/odom", 10, &SensorProcessor::odomCallback, this)),
                                           scan_sub_(nh.subscribe("/scan", 1, &SensorProcessor::scanCallback, this)) ,
                                           tf_listener_(tf_buffer_) // 初始化tf监听器 必须保留此行以激活监听
                                           {}

    void odomCallback(const nav_msgs::Odometry::ConstPtr &msg)
    {
        try
        {
            geometry_msgs::TransformStamped transform = tf_buffer_.lookupTransform("map", "base_link", ros::Time(0));
            current_position_.x = transform.transform.translation.x;
            current_position_.y = transform.transform.translation.y;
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
    //getCurrentYaw
    double getCurrentYaw() const { return current_yaw; }

    const geometry_msgs::Point &getCurrentPosition() const { return current_position_; }
    const sensor_msgs::LaserScan &getLatestScan() const { return latest_scan_; }

private:
    ros::Subscriber odom_sub_;
    ros::Subscriber scan_sub_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    double current_yaw = 0.0;
    geometry_msgs::Point current_position_;
    sensor_msgs::LaserScan latest_scan_;
};

class FrontierExplorer
{
public:
    FrontierExplorer() 
    {
        map_manager_ = std::make_unique<MapManager>(nh_);
        visualization_ = std::make_unique<VisualizationManager>(nh_);
        navigation_ = std::make_unique<NavigationController>(nh_);

        sensor_processor_ = std::make_unique<SensorProcessor>(nh_);

        signal(SIGINT, sigintHandler);
        exploration_enabled_ = false;
    }
    ~FrontierExplorer()
    {
        sensor_processor_.reset();
        map_manager_.reset();
        visualization_.reset();
        navigation_.reset();
    }

    void mainLoop()
    {
        ros::Rate rate(10);
        while (ros::ok())
        {
            // if (exploration_enabled_)
            {
                auto frontiers = frontier_detector_.detectFrontiers(map_manager_->getCurrentMap());
                auto filtered = frontier_detector_.filterLinearFrontiers(frontiers);

                visualization_->visualizeFrontiers(frontiers,map_manager_->getCurrentMap(), map_manager_->getResolution(),  VisualizationManager::FrontierColor::GREEN);

                if (!filtered.empty())
                {
                    auto best = selectBestFrontier(filtered,
                                                   map_manager_->getCurrentMap(),
                                                   map_manager_->getResolution(),
                                                   sensor_processor_->getCurrentPosition());

                    std::vector<geometry_msgs::Point> bast_point;
                    bast_point.push_back(best);
                    visualization_->visualizeFrontiers(bast_point,map_manager_->getCurrentMap(), map_manager_->getResolution(),  VisualizationManager::FrontierColor::GREEN);

                    // navigation_->sendNavigationGoal(best,
                    //                                map_manager_->getCurrentMap(),
                    //                                map_manager_->getResolution(),
                    //                                sensor_processor_->getCurrentYaw(),
                    //                                sensor_processor_->getCurrentPosition(),
                    //                                sensor_processor_->getLatestScan());
                }
                
            }
            ros::spinOnce();
            rate.sleep();
        }
    }

    static void sigintHandler(int sig)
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

private:
    ros::NodeHandle nh_;
    FrontierDetector frontier_detector_;

    std::unique_ptr<MapManager> map_manager_;
    std::unique_ptr<VisualizationManager> visualization_;
    std::unique_ptr<NavigationController> navigation_;
    std::unique_ptr<SensorProcessor> sensor_processor_;

    bool exploration_enabled_;

    geometry_msgs::Point selectBestFrontier(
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
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "frontier_exploration_node");
    FrontierExplorer explorer;
    explorer.mainLoop();
    return 0;
}


