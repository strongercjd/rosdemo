功能包说明

查看ros版本命令

先启动roscore,查询命令如下

```
$ rosparam get /rosdistro
'noetic

  '
```

编译后新开一个终端窗口，需要先执行命令,作用是将当前工作空间的编译结果加载到当前 shell 环境中
```bash
source ./devel/setup.bash
```

# 1.urdf_rviz

主要是熟悉urdf语法，用于在rviz中显示模型，命令如下

```
roslaunch urdf_rviz demo.launch
```

其中arbotix_ros节点主要控制机器人模型在rviz中移动的，发布/cmd_vel话题，或者使用teleop_twist_keyboard节点控制

```
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```

需要提前安装teleop_twist_keyboard

```
sudo apt-get install ros-<ROS版本>-teleop-twist-keyboard
```

# 2.urdf_gazebo

主要是urdf和gazebo的综合应用,启动gazebo和rviz环境，在rviz中显示机器人模型和激光雷达数据

启动gazebo仿真环境命令

```
roslaunch urdf_gazebo demo_gazebo.launch 
```

启动rviz仿真环境命令

```
roslaunch urdf_gazebo demo_gazebo_rviz.launch 
```
> 注意：需要先启动gazebo仿真环境，再启动rviz环境，因为设置robot_description参数命令在demo_gazebo.launch 中

```
<!-- 设置参数 -->
<param name="robot_description" command="$(find xacro)/xacro $(find urdf_gazebo)/urdf/mycar.urdf.xacro" />
```

# 3.navigation

主要是导航仿真包

请先安装相关的ROS功能包:

安装 gmapping 包(用于构建地图):sudo apt install ros-<ROS版本>-gmapping

安装地图服务包(用于保存与读取地图):sudo apt install ros-<ROS版本>-map-server

安装 navigation 包(用于定位以及路径规划):sudo apt install ros-<ROS版本>-navigation

## **SLAM建图**

启动命令顺如如下

启动gazebo仿真环境命令

```
roslaunch urdf_gazebo demo_gazebo.launch 
```

启动rviz仿真环境命令

```
roslaunch urdf_gazebo demo_rviz.launch 
```

启动SLAM建图节点

```
roslaunch navigation nav_slam.launch
```

启动键盘控制机器人节点

```
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```

控制机器人走完整个房间后，保存建图

```
rosrun map_server map_saver -f map
```

此命令将会在命令执行的目录中生成map文件

## **定位服务**

启动gazebo仿真环境命令

```
roslaunch urdf_gazebo demo_gazebo.launch 
```

启动rviz仿真环境命令

```
roslaunch urdf_gazebo demo_rviz.launch 
```

启动键盘控制机器人节点

```
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```

启动定位节点

```
roslaunch navigation nav_amcl_test.launch 
```

启动nav_amcl_test.launch 时包含了同级目录中的nav_amcl.launch

## **导航服务**

启动gazebo仿真环境命令

```
roslaunch urdf_gazebo demo_gazebo.launch 
```

启动rviz仿真环境命令

```
roslaunch urdf_gazebo demo_rviz.launch 
```

启动键盘控制机器人节点

```
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```

启动movebase导航节点

```
roslaunch navigation nav_test.launch
```

启动nav_test.launch 时包含了同级目录中的nav_movebase.launch

## **自主建图**

所谓的自主建图，就是启动完所有节点后，在rviz仿真环境的菜单栏中使用2D Nav Goal功能给定一个指定位置，机器人就会移动到指定位置，在这个过程中完成建图。

启动gazebo仿真环境命令

```
roslaunch urdf_gazebo demo_gazebo.launch 
```

启动rviz仿真环境命令

```
roslaunch urdf_gazebo demo_rviz.launch 
```

启动SLAM建图节点

```
roslaunch navigation nav_slam.launch
```

启动自主建图服务

```
roslaunch navigation nav_slam_auto.launch
```

启动nav_slam_auto.launch就是启动movebase节点和acml定位节点，和nv_test.launch不同的是，nv_test.launch启动后会加载已有的地图。

# 4.tiny_slam

使用tiny_slam建图流程和gmapping一样的，启动gmapping换成启动tiny_slam，命令如下

```
roslaunch tiny_slam tinyslam_run.launch 
```

# rosdemo

rosdemo是一个ros的demo包，只打印时间。

如果没有language其他节点，需要先运行rosmake
```bash
rosmaster
```
然后运行rosdemo
```bash
rosrun ros_demo ros_demo_node
```
