# 机械臂视觉引导抓取

## 两个实验

- [red_block_auto_pick](red_block_auto_pick/) 对应原 test1，使用 OpenCV 识别红色物块，根据图像中心点选择已标定抓取点，生成机械臂动作序列。
- [color_select](color_select/) 对应原 test2，支持指定红色或黄色物块，目标缺失时通过底座摆动反馈。

![自动检测结果](red_block_auto_pick/camera_captures/auto_select_detection.jpg)

两份实验均保留各自的 Python 模块、配置、PowerShell 启动脚本、标定及测试图像和视频。

## 核心技术

颜色识别根据 OpenCV HSV 阈值和轮廓获取目标中心与面积。标定模块匹配最近的已验证图像点并生成抓取计划，串口模块通过 CH340 以 115200 波特率发送舵机 PWM 控制命令。HP60C 相机模块通过 ctypes 与厂商相机 SDK 交互。

调试截图中的 depth=0，因此已有抓取实验按图像位置标定完成。

## 运行条件

在 Windows 下需要 Python、NumPy、OpenCV、pyserial、HP60C 相机及兼容的 Angstrong 相机 SDK。请在本目录建立 .venv，并按源码 `hp60c_sdk.py` 中的目录查找规则放置厂商 SDK。原始 SDK 安装包和虚拟环境未包含。

分别进入两个实验目录，使用对应的 `run_auto_select.ps1` 或 `run_color_select.ps1` 启动，默认干运行。真实机械臂动作由 `-Send` 开关启用，需要完成实际硬件标定。颜色选择脚本可用 `-Color red` 或 `-Color yellow` 指定目标。
