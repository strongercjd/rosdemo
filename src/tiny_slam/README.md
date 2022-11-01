### TinySLAM C++ implementation for ROS

[![Build Status](http://build.ros.org/buildStatus/icon?job=Jdoc__tiny_slam__ubuntu_trusty_amd64)](http://build.ros.org/job/Jdoc__tiny_slam__ubuntu_trusty_amd64/)

# Description

This package provides ROS implentation of the tinySLAM (https://openslam.org/tinyslam.html) that is one of the most simpliest and lightweight SLAM methods. Current implementation(实现) is compatible with ROS Jade and adds some improvements(改进) to the original(起初的) method:

> 此软件包提供了tinySLAM的ROS实现，tinySLAM是最简单、最轻量级的SLAM方法之一。当前的实现与ROS Jade兼容，并对原始方法进行了一些改进：
>

the alternative(可供替代的) model of a grid(网格) map cell that keeps track of the average of all stored effective values (probability(可能性) of being occupied(占用) with scan’s quality taken into account);

> 网格地图单元的替代模型，跟踪所有存储的有效值的平均值(考虑扫描质量而被占用的概率)；

an option to compute probability(可能性) of a cell being occupied based on how the laser beam(激光束) splits(分割) the cell (the original implementation uses the constant value).

> 一个选项，用于根据激光如何分割单元来计算单元被占用的概率(原始实现使用常数值)。

# Hardware Requirements

Current implementation supposes that the robot provides odometry data and laser scan measurements from the horizontally(水平) mounted(安装的) fixed(固定的) laser scanner. These data should be provided through the ROS topics (see Subscribed topics).

> 目前的实现假设机器人从水平安装的固定激光扫描器提供里程计数据和激光扫描测量。这些数据应通过ROS话题提供(请参阅订阅话题)。

# Example

Use the provided launch-file to run and configure tinySLAM node:

> roslaunch tiny_slam tinyslam_run.launch path:=[path to dataset]

Dataset(数据集) should be in BAG format (http://wiki.ros.org/rosbag). You also may comment(注释) out rosbag node in the launch file if you use the real-time data or replace it with some other dataset player.

# Nodes 

## tiny_slam

The tiny_slam node takes in(接收) [sensor_msgs/LaserScan](http://docs.ros.org/api/sensor_msgs/html/msg/LaserScan.html) messages and odometry data from /tf topic and builds a map ([nav_msgs/OccupancyGrid](http://docs.ros.org/api/nav_msgs/html/msg/OccupancyGrid.html)) that can be retrieved(检索) via(通过) the ROS topic /map.

### Subscribed Topics

* tf ([tf/tfMessage](http://docs.ros.org/api/tf/html/msg/tfMessage.html)) Transforms necessary to relate frames for laser, base, and odometry (see below)

  > 将激光、底座和里程计的框架关联起来所需的TF变换(见下文)

* laser_scan ([sensor_msgs/LaserScan](http://docs.ros.org/api/sensor_msgs/html/msg/LaserScan.html)) Laser scans to create the map from

### Published Topics

* map ([nav_msgs/OccupancyGrid](http://docs.ros.org/api/nav_msgs/html/msg/OccupancyGrid.html)) Get the map data from this topic (updated periodically(定期))

### Parameters

* **~cell_type** (string, default: “avg”)
  Accepted values: “avg” -- modified cell model; “base” -- original cell model

  > 可接受的值
  > "avg"--修改后的单元模型
  > "base"--原始单元模型

* **~occupancy_estimator** (string, default: "const")
  Accepted values: “const” -- original occupancy estimator; “area” -- dynamic occupancy estimator

  > “const” -- 原始占用率估计器
  > “area” -- 动态占有率估计器
  
* **~skip_exceeding_lsr_vals** (boolean, default: false)
  Determines how to handle out of range laser measurements: true -- ignore such measurements, false -- process as empty cells.

  > 确定如何处理超出范围的激光测量：true--忽略此类测量，false--处理为空单元格。
  
* **~base_occupied_prob** (float, default: 0.95)
  The initial probability of cell to be occupied (i.e. the probability of laser scan data to be valid)

  > 单元被占用的初始概率(即激光扫描数据有效的概率)

* **~base_empty_prob** (float, default: 0.01)
  The initial probability of cell to be empty (i.e. the probability of out of range laser scan data to be valid)
  
  > 单元格为空的初始概率(即超出范围的激光扫描数据有效的概率)

### Required tf Transforms
*base_link → odom_combined*: usually provided by the odometry system (e.g., the driver for the mobile base)

> base_link → odom_combined: 通常由里程计系统提供(例如，移动底座的驱动器)

### Provided tf Transforms
*map → robot_pose*: the current estimate of the robot's pose within the map frame 

> map → robot_pose: 地图框中对机器人姿势的当前估计

### Contributors

  - Artur Huletski 
  - Dmitriy Kartashov
  - Kirill Krinkin

Copyright (c) 2016 JetBrains Research, Mobile Robot Algorithms Laboratory
