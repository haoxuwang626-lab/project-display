#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import math
from PyQt5.QtWidgets import QApplication, QMainWindow, QGraphicsView, QGraphicsScene
from PyQt5.QtGui import QPainter
from PyQt5.QtCore import Qt, QPointF

from shapes import Circle, Spiral


class NonEditableCanvas(QGraphicsView):
    def __init__(self):
        super().__init__()
        self.scene = QGraphicsScene(self)
        self.setScene(self.scene)
        self.setRenderHint(QPainter.Antialiasing)
        self.setInteractive(False)

        self.circles = []
        self.spirals = []

    def add_circle(self, c):
        self.circles.append(c)
        c.draw(self.scene)

    def add_spiral(self, s):
        self.spirals.append(s)
        s.draw_spiral(self.scene)

    def export_to_kicad(self, filename="kicadexport.kicad_pcb"):
        pcb = []
        pcb.append(
            "(kicad_pcb (version 20211014) (generator python)\n"
            "  (layers (0 F.Cu signal) (31 B.Cu signal))\n"
        )

        for c in self.circles:
            pcb.append("  " + c.export_kicad())

        for s in self.spirals:
            for line in s.export_kicad().splitlines():
                pcb.append("  " + line)

        pcb.append(")")

        with open(filename, "w") as f:
            f.write("\n".join(pcb))


if __name__ == "__main__":
    app = QApplication(sys.argv)
    win = QMainWindow()
    canvas = NonEditableCanvas()
    win.setCentralWidget(canvas)
    win.showMaximized()

    # ========= 关键参数 =========
    spires = 10
    seg = 8
    pen_width = 0.127
    spacing = 0.127
    pitch = pen_width + spacing

    # 通孔参数
    via_diameter = 0.25  # 通孔外径
    via_drill = 0.15  # 钻孔直径

    angle_step = 2 * math.pi / seg
    N = spires * seg

    rot = math.pi / 8          # 22.5° → 上下左右平边
    desired_final_angle = 3 * rot # 接口方向补偿（保持不动）

    angle_offset = (desired_final_angle - N * angle_step) % (2 * math.pi)

    center = QPointF(300, 300)

    spiral = Spiral(
        center=center,
        spires=spires,
        pitch=pitch,
        pen_width=pen_width,
        segments_per_spire=seg,
        angle_offset=angle_offset
    )

    canvas.add_spiral(spiral)

    canvas.add_circle(Circle(center=center, diameter=via_diameter, drill=via_drill, pen_width=0.05, border_color=Qt.red))
    canvas.add_circle(Circle(center=spiral.endPoint(), diameter=via_diameter, drill=via_drill, pen_width=0.05, border_color=Qt.red))

    canvas.export_to_kicad()

    sys.exit(app.exec_())
