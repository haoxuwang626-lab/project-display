# 基于电磁驱动的自动化棋盘系统设计与实现

面向金属棋子的电磁驱动，研究 PCB 平面螺旋线圈的参数化设计、多层线圈阵列布局与自动布线方法。使用 Python 开发 KiCad 插件，实现由单个八边形近似阿基米德螺旋线圈到六层 PCB 线圈阵列的扩展。

## 项目职责

- 分析平面螺旋线圈的磁场特性，研究线圈匝数、线宽、线间距等几何参数。
- 基于 Python 与 KiCad Action Plugin 机制进行参数化线圈生成。
- 独立完成六层 PCB 线圈阵列布局及输入、输出端自动布线插件开发。
- 对比手动优化与自动布线方案，分析路径组织及设计规则约束。

## 六层 PCB 设计

![六层铜层布线](docs/images/automatic_routing_layers.png)

上图根据自动布线 PCB 原始线段坐标绘制，用于查看各铜层结构。六层中，前五层布置不同位置的线圈及输出引线，B.Cu 用于中心过孔到输入排针的布线。设计包含 33 个中心过孔，输入与输出端各使用一个排针。

| 铜层 | 线圈数量 |
| --- | ---: |
| F.Cu | 9 |
| In1.Cu | 6 |
| In2.Cu | 6 |
| In3.Cu | 6 |
| In4.Cu | 6 |
| B.Cu | 输入端布线 |

- [手动优化 PCB](pcb/Optimisation_manuelle.kicad_pcb)
- [自动布线 PCB](pcb/Routage_automatique.kicad_pcb)

## 八边形螺旋线圈生成

独立的 [Start.py](coil_generator/Start.py) 与 [shapes.py](coil_generator/shapes.py) 可通过 PyQt5 生成线圈并导出 KiCad PCB。参数包括匝数、线宽、线间距、角度以及通孔尺寸。

默认独立示例使用 10 匝，每匝 8 个线段，线宽与线间距均为 0.127 mm。螺旋的角度步长为 45°，径向节距为线宽与线间距之和，每段按该节距的八分之一增加半径，从而实现八边形近似的螺旋结构。

最终 [spiral_tp_action.py](kicad_plugins/spiral_tp_action.py) 将这套算法集成到 KiCad PCB 编辑器，默认 100 匝，通过输入框调整线宽、间距及匝数，并直接生成 F.Cu 线段、中心过孔和末端测试点。

## 自动布线插件

```mermaid
flowchart LR
    A[参数化八边形线圈] --> B[多层阵列布局]
    B --> V[中心过孔]
    B --> T[末端 TestPoint]
    V --> I[Center_to_IN]
    T --> O[TP_to_OUT]
    I --> IN[IN 排针]
    O --> OUT[OUT 排针]
```

| 源码 | 功能 |
| --- | --- |
| [spiral_tp_action.py](kicad_plugins/spiral_tp_action.py) | 参数化生成线圈、中心过孔与末端测试点 |
| [Center_to_IN.py](kicad_plugins/Center_to_IN.py) | 根据中心过孔 Y 坐标分成七行，在行内按 X 坐标排序，将 33 个过孔依次连接至 IN 排针 |
| [TP_to_OUT.py](kicad_plugins/TP_to_OUT.py) | 识别末端 TestPoint，按空间位置聚类并依据选定铜层的 OUT 引脚映射完成输出布线 |

插件从 PCB 的默认 NetClass 获取设计间距，并以线宽和间距之和构建不同走线路径的通道偏移量。

## 手动与自动布线对比

![B.Cu 输入布线比较](docs/images/input_routing_comparison.png)

左侧是手动优化的输入层走线，包含斜向转折及局部路径调整。右侧使用按行分配通道和阶梯偏移的规则生成直角路径。两个文件均为六层 PCB，并保留 33 个中心过孔。原资料提供了两种布线方案的设计文件，没有可核实的运行时间或实测磁场数据。

## 使用方法

独立生成器需要 Python 和 PyQt5。在 coil_generator 目录安装 PyQt5 后运行 `python Start.py`，输出到 `kicadexport.kicad_pcb`。指定匝数、线宽和线间距可直接修改 Start.py 中的参数。

KiCad 插件使用 pcbnew 与 wx。原 PCB 文件由 KiCad 9.0 保存。各插件通过 ActionPlugin 注册，需要在 KiCad PCB 编辑器的脚本环境加载；执行布线插件时需要使用具有对应 IN、OUT 排针及中心过孔、末端 TestPoint 的布线前工程。最终已布线 PCB 可以在 KiCad 中直接查看。本次整理未重新运行插件或执行 DRC。

[中文项目报告（PDF）](docs/pro报告中文.pdf)
