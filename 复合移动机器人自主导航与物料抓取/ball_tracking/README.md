# YOLO 足球识别与运动控制

## ROS 2 节点

ROS 2 Python 包位于 [ball_detector_ros2](ball_detector_ros2/)。

| 文件 | 功能 |
| --- | --- |
| [ball_detector_node.py](ball_detector_ros2/ball_detector_ros2/ball_detector_node.py) | RGB、深度和相机内参同步，YOLO 检测、深度过滤、三维位置计算和目标信息发布 |
| [ball_striker_directional_node.py](ball_detector_ros2/ball_detector_ros2/ball_striker_directional_node.py) | 根据目标位置及里程计执行搜索、预定位、最终对准、撞球及后退状态逻辑 |
| [ball_striker_target_node.py](ball_detector_ros2/ball_detector_ros2/ball_striker_target_node.py) | 定向撞球控制的另一实现版本 |
| [follow_ball_node.py](ball_detector_ros2/ball_detector_ros2/follow_ball_node.py) | 目标跟随 |
| [turn_control_test.py](ball_detector_ros2/ball_detector_ros2/turn_control_test.py) 和 [turn_control_logger.py](ball_detector_ros2/ball_detector_ros2/turn_control_logger.py) | 转向控制测试和记录 |

检测节点订阅相机 RGB 图像、Depth 图像和 CameraInfo，结合目标框内部有效深度和相机内参计算目标位置，发布 `/ball_detector/ball_point` 和 `/ball_detector/ball_info`。控制节点结合 `/odom` 输入，通过 `/cmd_vel` 输出底盘速度指令。

## 定向撞球逻辑

```mermaid
flowchart LR
    A[搜索目标] --> B[等待稳定]
    B --> C[转向并移动至预定位点]
    C --> D[转向并移动至撞球准备点]
    D --> E[对准与视觉微调]
    E --> F[撞球]
    F --> G[后退]
    G --> H[等待重启]
    H --> A
```

## 构建和运行

将本目录的 `ball_detector_ros2` 功能包放入 ROS 2 工作区的 src 下。在 ROS 2 Foxy、cv_bridge、message_filters、image_geometry、NumPy、OpenCV、Ultralytics、nav_msgs 等依赖可用的环境中构建：

```bash
colcon build --packages-select ball_detector_ros2
source install/setup.bash
```

启动检测时需通过 ROS 参数 `model_path` 提供已训练的足球检测权重。对应的足球模型权重尚未在本地整理来源中发现。目录中原有的酸奶盒检测训练实验属于不同任务，故未纳入此模块。

检测节点入口为 `ros2 run ball_detector_ros2 ball_detector_node`，定向控制节点入口为 `ros2 run ball_detector_ros2 ball_striker_directional_node`。运行控制节点需要与实际机器人底盘、里程计和相机连接，并核对模型与话题配置。
