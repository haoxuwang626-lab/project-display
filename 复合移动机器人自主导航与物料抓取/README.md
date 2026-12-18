# 复合移动机器人自主导航与物料抓取

面向室内自动化物料搬运场景，参与移动机器人导航、视觉感知、运动控制与机械臂抓取系统的开发和实机调试。项目包含三个独立的实验模块。

## 主要工作

| 模块 | 技术与成果 |
| --- | --- |
| [自主导航](navigation/README.md) | LIMO Pro、ROS 2 Foxy、Cartographer、Nav2、RViz。完成二维激光 SLAM 建图、地图导航和雷达避障实验。 |
| [足球识别与运动控制](ball_tracking/README.md) | 独立开发 ROS 2 Python 节点，使用 YOLOv8、RGB-D 相机、深度滤波、三维定位、里程计与有限状态机，实现足球搜索、对准和定向撞球。 |
| [机械臂视觉抓取](arm_grasping/README.md) | Python、OpenCV、HP60C 相机、串口 PWM 控制。实现红色目标自动抓取、红黄目标选择与目标缺失反馈。 |

## 系统架构

```mermaid
flowchart TD
    L[激光雷达与里程计] --> S[Cartographer 建图与定位]
    S --> N[Nav2 路径规划与避障]
    N --> B[移动底盘]
    C[RGB-D 相机] --> Y[YOLO 目标检测及深度定位]
    Y --> F[足球运动控制状态机]
    F --> B
    H[HP60C 相机] --> V[OpenCV 颜色识别]
    V --> P[标定点及抓取动作规划]
    P --> A[串口 PWM 控制机械臂]
```

## 实验展示

### 自主导航

![RViz 导航与定位状态](navigation/results/rviz_navigation_process.png)

可在 RViz 观察二维地图、激光扫描、定位和 Nav2 导航状态。导航现场视频保存在 [results](navigation/results/) 中。

### 机械臂抓取

| 红色目标 | 黄色目标 |
| --- | --- |
| ![红色物块识别](arm_grasping/color_select/red.png) | ![黄色物块识别](arm_grasping/color_select/yellow.png) |

通过颜色阈值确定物块位置，再匹配预先标定的抓取点并生成舵机控制序列。原始实验截图中的深度值为 0，抓取使用二维中心点和标定位置。

本项目展示保存于本地的源码、配置及实验记录。各模块需要相应的机器人平台、传感器或厂商驱动才能运行。相关实机实验结果源自已有实验记录，整理后的目录尚未重新进行实机测试。
