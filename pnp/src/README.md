#  装甲板识别与单目位姿解算
## 1.简介
本项目基于 C++、OpenCV 与 ROS 2 实现了从工业相机实时取流、装甲板识别，到相机标定及单目位姿解算
## 2. 工程架构（核心解耦）
工程分为以下独立包：
*   `armor_interfaces`：独立消息接口包，定义检测消息契约 `ArmorDetection.msg`。
*   `armor_detector_core`：**纯 C++ 无状态算法库**（不依赖 `rclcpp`、`cv_bridge`）。

*   `armor_detector_ros`：ROS 2 节点包，负责加载 `camera.yaml`、订阅图像、调用核心库并发布位姿/检测结果。
*   `hik_camera_pkg`：海康工业相机取流节点，支持海康与迈德威视双型号
>**修复了由于更换电脑导致相机sdk路径不匹配的问题**
## 3. 构建与运行方式
### 3.1 环境依赖
*   Ubuntu 22.04 + ROS 2 Humble
*   OpenCV 4.5+
*   海康 MVS SDK (`/opt/MVS`)、迈德威视 Linux SDK
### 3.2 编译
```bash
cd ~/桌面/rm_auto_aim_ws/pnp
colcon build
source install/setup.bash
```
### 3.3启动
* 终端1（相机节点）：
```bash
ros2 run hik_camera_pkg hik_camera_node
```
* 终端2（检测位姿势节点）：
```bash
ros2 run armor_detector_ros detector_node
```
## 4. 相机标定说明
*  **标定工具**：ROS 2 `camera_calibration` + 9×6 内角点棋盘格（25mm）
*  **标定结果**（详见 `config/camera.yaml`）：
   -   分辨率：1280 × 1024
   -   内参矩阵 `camera_matrix`：`fx≈1317.31, fy≈1316.13, cx≈622.26, cy≈502.40`
    
   -   畸变系数 `distortion_coefficients`：`[-0.082789, 0.140001, -0.000354, 0.000132, 0.0]`
## 5. 实物验证与误差分析

在 4 种典型工况下记录测距结果（卷尺基准：相机光心到装甲板中心平面的直线距离）：

| 工况 | 实测距离(m) | PnP测距(m) | 重投影误差(px) | 测距误差 |
| :--- | :---: | :---: | :---: | :---: |
| 近处正对 | 0.50 | 0.576 | 0.96 | +15.2% |
| 远处正对 | 2.00 | 1.811 | 0.28 | -9.45% |
| 靠近画面边缘 | 0.80 | 0.680 | 4.03 | -15.0% |
| 明显倾斜 | 0.80 | 0.755 | 3.72 | -5.6% |
                                                                        
