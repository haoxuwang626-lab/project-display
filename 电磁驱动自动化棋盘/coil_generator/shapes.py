#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
from PyQt5.QtCore import Qt, QRectF, QPointF
from PyQt5.QtGui import QPen, QBrush


class Circle:
    def __init__(self, center=QPointF(0, 0), diameter=0.25, drill=None,
                 pen_width=0.25, fill_color=Qt.transparent, border_color=Qt.blue):
        self.center = center
        self.diameter = diameter  # 通孔外径
        self.drill = drill if drill is not None else diameter*0.6  # 钻孔直径 0.15
        self.pen_width = pen_width
        self.fill_color = fill_color
        self.border_color = border_color

    def draw(self, scene):
        rect = QRectF(
            self.center.x() - self.diameter / 2,
            self.center.y() - self.diameter / 2,
            self.diameter,
            self.diameter
        )
        pen = QPen(self.border_color)
        pen.setWidthF(self.pen_width)
        brush = QBrush(self.fill_color)
        scene.addEllipse(rect, pen, brush)

        # 可选：显示钻孔（内圆）
        drill_rect = QRectF(
            self.center.x() - self.drill / 2,
            self.center.y() - self.drill / 2,
            self.drill,
            self.drill
        )
        pen2 = QPen(Qt.red)
        pen2.setWidthF(0.05)
        scene.addEllipse(drill_rect, pen2, brush)

    def export_kicad(self):
        # KiCad via格式: (via (at X Y) (size 外径) (drill 钻孔))
        return f"(via (at {self.center.x()} {self.center.y()}) (size {self.diameter}) (drill {self.drill}))"


class Spiral:
    def __init__(self, center=QPointF(0, 0),
                 spires=10,
                 pen_width=0.127,
                 pitch=0.254,
                 segments_per_spire=8,
                 color=Qt.green,
                 angle_offset=None):

        self.center = center
        self.spires = spires
        self.pitch = pitch
        self.segments_per_spire = segments_per_spire
        self.pen_width = pen_width
        self.color = color
        self.angle_offset = angle_offset

        self.global_diameter = 2 * self.pitch * self.spires

    def _base_params(self):
        angle_step = 2 * math.pi / self.segments_per_spire
        radius_step = self.pitch * angle_step / (2 * math.pi)
        angle0 = self.angle_offset if self.angle_offset is not None else (-math.pi / 2) % angle_step
        return angle0, angle_step, radius_step

    def draw_spiral(self, scene):
        angle, angle_step, radius_step = self._base_params()

        pen = QPen(self.color)
        pen.setWidthF(self.pen_width)

        r = self.pen_width / 2
        x_prev = self.center.x() + r * math.cos(angle)
        y_prev = self.center.y() + r * math.sin(angle)

        for _ in range(self.spires * self.segments_per_spire):
            angle += angle_step
            r += radius_step

            x = self.center.x() + r * math.cos(angle)
            y = self.center.y() + r * math.sin(angle)

            scene.addLine(x_prev, y_prev, x, y, pen)
            x_prev, y_prev = x, y

        return QPointF(x_prev, y_prev)

    def endPoint(self):
        angle, angle_step, radius_step = self._base_params()

        r = self.pen_width / 2
        x = self.center.x() + r * math.cos(angle)
        y = self.center.y() + r * math.sin(angle)

        for _ in range(self.spires * self.segments_per_spire):
            angle += angle_step
            r += radius_step
            x = self.center.x() + r * math.cos(angle)
            y = self.center.y() + r * math.sin(angle)

        return QPointF(x, y)

    def export_kicad(self):
        angle, angle_step, radius_step = self._base_params()

        r = self.pen_width / 2
        x_prev = self.center.x() + r * math.cos(angle)
        y_prev = self.center.y() + r * math.sin(angle)

        out = []

        for _ in range(self.spires * self.segments_per_spire):
            angle += angle_step
            r += radius_step

            x = self.center.x() + r * math.cos(angle)
            y = self.center.y() + r * math.sin(angle)

            out.append(
                f"(segment (start {x_prev} {y_prev}) (end {x} {y}) (width {self.pen_width}))"
            )

            x_prev, y_prev = x, y

        return "\n".join(out)
