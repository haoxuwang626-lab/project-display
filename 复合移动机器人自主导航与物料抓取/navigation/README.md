# LIMO Pro 自主导航

## 实验流程

在 LIMO Pro 与 ROS 2 Foxy 环境中启动底盘和激光雷达，使用 Cartographer 建立二维栅格地图并保存，再通过 Nav2 加载地图、在 RViz 设置初始位姿和目标点，完成路径规划及激光避障。

原实习报告记录的启动命令如下。以下命令需要平台自带的 `limo_bringup` 功能包。

```bash
ros2 launch limo_bringup limo_start.launch.py
ros2 launch limo_bringup cartographer.launch.py
```

建图结束后，使用 Nav2 的 `nav2_map_server` 中的 `map_saver_cli` 保存地图。将实际地图配置到 `limo_nav2.launch.py` 中，再在 ROS 2 工作区编译和启动导航。

```bash
colcon build
ros2 launch limo_bringup limo_nav2.launch.py
```

在 RViz 中通过 **2D Pose Estimate** 校正位姿，通过 **Navigation2 Goal** 发送目标点。

## 实验结果

![RViz 导航效果](results/rviz_navigation_process.png)

实验记录显示导航与定位均处于 active 状态，并保留了原始导航视频。此目录内的资料为实机操作记录，原平台的地图文件及完整 Nav2 工作区未在当前整理来源中找到。
