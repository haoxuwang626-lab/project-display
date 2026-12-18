# STM32 环境监测板

基于 STM32F446RET6 自主设计环境监测开发板。通过 DHT11 采集环境温度和相对湿度，使用 LCD1602 实时显示，结合板载红绿双色 LED 实现超限报警和传感器故障提示。

## 项目职责

- 使用 KiCad 完成电路原理图设计、器件选型、四层 PCB 布局布线和生产文件输出。
- 设计 DC/DC 电源转换、SWD 下载调试接口，以及独立的 USB-C 供电与 CH340C USB 转串口接口原理图。
- 参与 C 语言温湿度采集、LCD 四位并口驱动、阈值判断和双色 LED 状态提示等功能开发。
- 参与 PCB 实板测试、固件烧录与软硬件联调。

## 系统架构

```mermaid
flowchart LR
    P[外部 5 V 供电] --> D[TPS562201 DC/DC]
    D --> M[STM32F446RET6]
    S[DHT11] -->|单线通信| M
    T[TIM3 微秒计时] --> M
    M -->|四位并口| L[LCD1602]
    M -->|GPIO| E[红绿双色 LED]
    B[ST-LINK] -->|SWD| M
```

## 硬件设计

| 模块 | 实现 |
| --- | --- |
| 主控 | STM32F446RET6（LQFP-64） |
| 电源 | TPS562201DDCR DC/DC 电源转换 |
| 下载与调试 | SWD 接口，外接 ST-LINK |
| 传感器 | DHT11 单线接口 |
| PCB | 四层铜，F.Cu、In1.Cu、In2.Cu、B.Cu |
| USB 接口设计 | USB-C、CH340C、USBLC6-2SC6 ESD 防护 |

- [KiCad 工程](hardware/environment_monitor.kicad_pro)
- [主控及电源原理图](hardware/environment_monitor.kicad_sch)
- [独立 USB 接口原理图](hardware/usb_interface.kicad_sch)
- [PCB 布局布线文件](hardware/environment_monitor.kicad_pcb)
- [生产文件、BOM、坐标与网表](hardware/production/)

USB-C 与 CH340C 部分保存在独立原理图中。当前实板对应的主 PCB 与生产 BOM 未包含这些 USB 器件，最终 LCD 版本的固件使用原 UART 引脚作为 LCD 数据线。

## 软件实现

应用源码位于 [env_monitor.c](firmware/EnvironmentMonitor/Core/Src/env_monitor.c)，由 [main.c](firmware/EnvironmentMonitor/Core/Src/main.c) 初始化系统时钟、GPIO 和 TIM3 后调用。

1. 以约 2.5 秒为采样周期，使用 TIM3 的 1 µs 计数测量 DHT11 数据位的高电平宽度。
2. 解码 40 位数据帧，进行校验和、数据范围及边沿超时检查。
3. 使用 LCD1602 的四位并口显示整数温度与相对湿度。
4. 根据 30 °C 和 70% RH 阈值控制板载红绿双色 LED。

| 状态 | LCD1602 | LED |
| --- | --- | --- |
| 启动 | 温湿度占位符 | 绿灯闪烁 |
| 正常 | 温湿度实测值 | 绿灯常亮 |
| 温度 ≥ 30 °C 或湿度 ≥ 70% RH | 温湿度实测值 | 红灯闪烁 |
| 传感器读取失败 | 温湿度占位符 | 红绿交替闪烁 |

完整的源码解释、GPIO 对应关系、实际接线及固件烧录方法见 [环境监测工程说明](docs/环境监测工程说明.md)。

## 工程与测试资料

- [STM32CubeIDE 工程](firmware/EnvironmentMonitor/) 包含完整 Core、HAL、CMSIS、CubeMX 配置和工程配置。
- [原始应用编译产物](results/firmware/EnvironmentMonitor.elf) 为 LCD 四位并口版。
- [实板测试固件](results/board_test/) 保留原板卡测试程序的 HEX 和 ELF。

原始工程说明记录了 LCD 四位并口版上板运行结果，支持温湿度显示、阈值告警和传感器故障提示。资料中没有实板照片或视频。整理后的工程尚未重新编译或进行实板测试。

在 KiCad 中打开 hardware 下的 .kicad_pro 文件查看设计。在 STM32CubeIDE 中导入 firmware/EnvironmentMonitor 工程并重新编译，需要进行烧录时使用 ST-LINK 连接 SWD。
