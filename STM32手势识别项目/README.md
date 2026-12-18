# STM32 手势识别项目（Hackathon）

基于 EDU32F103 开发板和 LSM6DSL 加速度传感器，构建嵌入式手势识别系统。使用 PyTorch 训练卷积神经网络，将模型转换成 16 位定点 C 代码，在 STM32 上进行推理，并通过串口向上位机发送识别结果，可用于游戏动作控制和人机交互。

## 系统架构

```mermaid
flowchart LR
    A[LSM6DSL 三轴加速度] --> B[数据采集与人工标注]
    B --> C[40 点切窗与逐轴减均值]
    C --> D[PyTorch CNN 训练]
    D --> E[Qualia CodeGen 定点 C 模型]
    E --> F[STM32 固件推理]
    F --> G[串口输出识别结果]
```

## 技术实现

- 采集三轴加速度数据，采样间隔为 50 ms，使用 Label Studio 标注动作的起止区间。
- 提取 40 × 3 的固定窗口，并进行逐轴减均值预处理。
- 训练包含 1,605 个参数的 CNN，使用 8 个卷积滤波器、ReLU 和线性分类层。
- 采用 Qualia CodeGen 生成 16 位定点 C 模型，使用 32 位整数累加，选择 10 个小数位。
- STM32 固件实现原始采集、实时推理和评估模式，并通过 USB CDC 串口与上位机通信。

| 分类索引 | 手势 |
| --- | --- |
| 0 | 画圈（Cercle） |
| 1 | 向下挥动（Haut en bas） |
| 2 | 挥手打招呼（Bonjour） |
| 3 | 出拳（Coup de poing） |
| 4 | 上勾拳（Uppercut） |

## 项目资料

| 资料 | 内容 |
| --- | --- |
| [中文实验 Notebook](hackathon.ipynb) | 数据预处理、CNN 训练、增强实验、定点转换及验证，保留原始执行输出 |
| [dataset](dataset/) | 动作采集数据与标注，包含训练、验证和测试批次 |
| [标注配置](Setup%20de%20lab%C3%A9lisation/label_studio_config.xml) | Label Studio 三轴时序标注配置 |
| [model](model/) | 生成的定点 C 模型 |
| [firmware](firmware/) | STM32 应用源码、传感器接口、USB CDC、CubeMX 配置及 Makefile |
| [hardware results](reproduction_results/) | 实机预测结果、平均响应时间和原始采样记录 |
| [historical board results](historical_board_results/) | 原项目实机评估结果 |

## 实验结果

| 测试 | 结果 |
| --- | --- |
| 验证批次识别 | 39/50（78%） |
| 独立采集测试 | 17/27（62.96%） |
| 课程测试集实机评估 | 354/1,228（28.83%） |
| 浮点与定点预测一致性 | 1,228/1,228 |
| 实机平均响应时间 | 约 24.13 ms（含串口通信） |

模型已完成五分类推理和硬件部署验证。课程测试集准确率说明泛化能力仍有提升空间。实机评估的原始结果见 [评估报告](reproduction_results/board_summary.csv)。

## 复现说明

使用 Python、PyTorch、NumPy、Matplotlib、Qualia CodeGen、Jupyter 和 GCC 可运行 Notebook 中的训练和定点推理实验。课程提供的测试集需要自行放至 `Serveur/data/student/x_test.csv` 和 `Serveur/data/student/y_test.csv`；当前目录保留原实验输出与自采集数据。Notebook 可从项目根目录运行。

STM32 工程使用 `firmware/EDU32F103_v0.6.ioc`，需通过 STM32CubeMX 补齐匹配的 STM32F1 HAL、CMSIS 和 USB Device 库，再构建固件。自定义模型和应用源码已保留。使用 `verify_board.py` 进行实机验证需要原课程上位机服务器与开发板连接。整理后的目录尚未重新执行完整训练或固件编译。
