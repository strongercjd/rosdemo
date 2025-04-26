#include "FrontierDetector.h"

std::vector<geometry_msgs::Point> FrontierDetector::detectFrontiers(const nav_msgs::OccupancyGrid &map)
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
std::vector<std::vector<geometry_msgs::Point>> FrontierDetector::groupContinuousPoints(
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
std::vector<std::vector<geometry_msgs::Point>> FrontierDetector::filterLinearFrontiers(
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

bool FrontierDetector::fitLineRANSAC(const std::vector<geometry_msgs::Point> &points, std::vector<geometry_msgs::Point> &inliers)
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
