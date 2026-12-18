# FPGA 可编程波形发生器

本项目使用 VHDL 和 Nios II 嵌入式 C 程序，在 Cyclone V FPGA 上实现可编程波形发生器（GBF）。

## 主要功能

- FPGA 根据可编程参数生成梯形波、三角波、锯齿波和方波。
- Nios II 通过 Avalon-MM 接口写入波形参数，提交后由硬件在指定状态切换参数。
- 通过四个按键选择波形，使用六位七段数码管显示当前波形名称。
- 使用 ModelSim 验证模块行为，使用 Quartus Signal Tap 和导出的 CSV 数据观察硬件输出。

## 系统架构

```mermaid
flowchart LR
    KEY[按键] --> CPU[Nios II]
    CPU --> HEX[七段数码管]
    CPU --> A[Avalon-MM]
    A --> P[参数接口]
    CLK[时钟] --> D[分频模块]
    D --> G[波形生成模块]
    P --> G
    G --> VS[10 位波形输出 Vs]
```

## 最终版本

[final/](final/) 对应原始 1214 工程。

- [GBF_NIOS.qpf](final/GBF_NIOS.qpf) — Quartus 工程入口。
- [GBF_NIOS.qsys](final/GBF_NIOS.qsys) — Platform Designer 系统配置。
- [GBF/](final/GBF/) — VHDL 自定义硬件模块。
- [GBF_with_keys_hexs](final/software/GBF_with_keys_hexs/hello_world.c) — 按键选波、数码管显示和参数写入的应用程序。
- [GBF](final/software/GBF/hello_world.c) — 三角波参数写入示例。

硬件工程保持原有相对目录布局。工具环境为 Quartus Prime Lite 18.1，目标器件为 Cyclone V 5CSXFC6D6F31C6。重新构建时需用 Platform Designer 生成 GBF_NIOS 综合文件，并在 Nios II SBT 中依据生成的系统描述重新创建 BSP 和应用工程，导入对应的 hello_world.c。原始编译数据库、生成的 IP 和 BSP 不包含在此目录中。整理后的工程尚未重新编译。

## 开发过程

| 阶段 | 原始目录 | 内容 |
| --- | --- | --- |
| [模块仿真](development/01-module-simulation/) | 1209 | 分频器、波形发生器、Testbench、ModelSim 脚本 |
| [Avalon 接口集成](development/02-avalon-integration/) | 1210 | FPGA 模块集成、Avalon 接口与正反例测试 |
| [JTAG 调试](development/03-jtag-debug/) | 12_11 | RTL 快照、波形切换 TCL 脚本 |
| [Nios II 集成](development/04-nios-integration/) | 1212 | RTL 快照、初期 C 控制程序 |

开发阶段的代码以历史快照保存。模块仿真脚本的路径已改为相对于脚本文件位置，以便在不同电脑上使用。

## 实验结果

- [最终版本波形与 CSV 数据](results/final/)
- [Nios II 集成阶段波形](results/nios-integration/)
- [JTAG 调试阶段波形及切换记录](results/jtag-debug/)

![最终版本波形记录](results/final/GBF_NIOS_Vs_with_key.png)

原始 Quartus Fitter 报告显示编译布局布线成功，使用 1,788 / 41,910 个 ALM（4%）和 3,124 个寄存器。[资源报告](results/final/GBF_NIOS.fit.summary) · [时序报告](results/final/GBF_NIOS.sta.summary)
