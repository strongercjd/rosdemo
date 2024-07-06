/*
 * slam_gmapping
 * Copyright (c) 2008, Willow Garage, Inc.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *   * Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *   * Neither the names of Stanford University or Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived from
 *     this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 */

/* Author: Brian Gerkey */

#include <ros/ros.h>

#include "slam_gmapping.h"

/*
gmapping算法思路
(1) 接收激光信息、里程计信息，并根据里程计信息构建误差模型；
(2) 初始化粒子群，遍历上一时刻粒子群，获取位姿、权重、地图；
(3) 通过里程计进行位姿更新，通过极大似然估计求得局部极值，获取最优粒子；
(4) 若未找到局部极值，通过观测模型对位姿更新；
(5) 若找到局部极值，选取周围k个粒子位姿，计算其高斯分布、均值、权重、方差，近似新位姿，并对对粒子位姿权重进行更新；
(6) 扩充地图、粒子群；
(7) 根据粒子权重离散程度选择是否对新的粒子位姿重采样。
*/

int main(int argc, char **argv)
{
  ros::init(argc, argv, "slam_gmapping");
  ROS_INFO("[cjd] slam_gmapping start! ");
  SlamGMapping gn;
  gn.startLiveSlam();
  ros::spin();

  return (0);
}
