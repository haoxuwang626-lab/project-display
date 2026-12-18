#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
from PyQt5.QtWidgets import QApplication, QMainWindow, QGraphicsView, QGraphicsScene
from PyQt5.QtGui import QPainter, QPen, QBrush
from PyQt5.QtCore import Qt, QRectF, QPointF
import math

class Circle:
    def __init__(self, center=QPointF(0, 0), diameter=100, pen_width=10, fill_color=Qt.transparent, border_color=Qt.blue):
        self._center = center
        self._diameter = diameter
        self._pen_width = pen_width
        self._fill_color = fill_color
        self._border_color = border_color

    @property
    def center(self):
        return self._center

    @center.setter
    def center(self, value):
        self._center = value

    @property
    def diameter(self):
        return self._diameter

    @diameter.setter
    def diameter(self, value):
        self._diameter = value

    @property
    def pen_width(self):
        return self._pen_width

    @pen_width.setter
    def pen_width(self, value):
        self._pen_width = value

    @property
    def fill_color(self):
        return self._fill_color

    @fill_color.setter
    def fill_color(self, value):
        self._fill_color = value

    @property
    def border_color(self):
        return self._border_color

    @border_color.setter
    def border_color(self, value):
        self._border_color = value

    def draw(self, scene):
        rect = QRectF(
            self._center.x() - self._diameter / 2,
            self._center.y() - self._diameter / 2,
            self._diameter,
            self._diameter
        )
        pen = QPen(self._border_color)
        pen.setWidth(self._pen_width)
        brush = QBrush(self._fill_color)
        scene.addEllipse(rect, pen, brush)

    def export_kicad(self):
        return f"(via (at {self._center.x()} {self._center.y()}) (size {self._diameter}) (drill {self._diameter / 2}))"

class Spiral:
    def __init__(self, center=QPointF(0, 0), spires=10, global_diameter=100, segments_per_spire=20, pen_width=10, color=Qt.green):
        self._center = center
        self._spires = spires
        self._global_diameter = global_diameter
        self._segments_per_spire = segments_per_spire
        self._pen_width = pen_width
        self._color = color

    @property
    def center(self):
        return self._center

    @center.setter
    def center(self, value):
        self._center = value

    @property
    def spires(self):
        return self._spires

    @spires.setter
    def spires(self, value):
        self._spires = value

    @property
    def global_diameter(self):
        return self._global_diameter

    @global_diameter.setter
    def global_diameter(self, value):
        self._global_diameter = value

    @property
    def segments_per_spire(self):
        return self._segments_per_spire

    @segments_per_spire.setter
    def segments_per_spire(self, value):
        self._segments_per_spire = value

    @property
    def pen_width(self):
        return self._pen_width

    @pen_width.setter
    def pen_width(self, value):
        self._pen_width = value

    @property
    def color(self):
        return self._color

    @color.setter
    def color(self, value):
        self._color = value

    def draw_spiral(self, scene):
        radius_increment = self._global_diameter / (2 * self._spires * self._segments_per_spire)
        angle_step = 2 * math.pi / self._segments_per_spire

        # Calculer l'angle de départ pour aligner le segment le plus bas horizontalement
        angle_offset = -math.pi / 2 % angle_step

        pen = QPen(self._color)
        pen.setWidth(self._pen_width)

        # Points de départ
        angle = angle_offset
        radius = 0
        x_prev = self._center.x() + radius * math.cos(angle)
        y_prev = self._center.y() + radius * math.sin(angle)

        for i in range(self._spires * self._segments_per_spire):
            angle += angle_step
            radius += radius_increment

            x = self._center.x() + radius * math.cos(angle)
            y = self._center.y() + radius * math.sin(angle)

            scene.addLine(x_prev, y_prev, x, y, pen)

            x_prev = x
            y_prev = y

        # Retourner la position finale de la spirale
        return QPointF(x_prev, y_prev)

    def endPoint(self):
        radius_increment = self._global_diameter / (2 * self._spires * self._segments_per_spire)
        angle_step = 2 * math.pi / self._segments_per_spire

        # Calculer l'angle de départ
        angle_offset = -math.pi / 2 % angle_step

        angle = angle_offset
        radius = 0
        x_prev = self._center.x() + radius * math.cos(angle)
        y_prev = self._center.y() + radius * math.sin(angle)

        for i in range(self._spires * self._segments_per_spire):
            angle += angle_step
            radius += radius_increment

            x_prev = self._center.x() + radius * math.cos(angle)
            y_prev = self._center.y() + radius * math.sin(angle)

        return QPointF(x_prev, y_prev)

    def last_segment_length(self):
        radius_increment = self._global_diameter / (2 * self._spires * self._segments_per_spire)
        angle_step = 2 * math.pi / self._segments_per_spire

        # Calculer l'angle de départ
        angle_offset = -math.pi / 2 % angle_step

        angle = angle_offset
        radius = 0
        x_prev = self._center.x() + radius * math.cos(angle)
        y_prev = self._center.y() + radius * math.sin(angle)

        for i in range(self._spires * self._segments_per_spire - 1):
            angle += angle_step
            radius += radius_increment

            x_prev = self._center.x() + radius * math.cos(angle)
            y_prev = self._center.y() + radius * math.sin(angle)

        # Calculer le dernier point
        angle += angle_step
        radius += radius_increment
        x_last = self._center.x() + radius * math.cos(angle)
        y_last = self._center.y() + radius * math.sin(angle)

        # Calculer la distance entre les deux points
        return math.sqrt((x_last - x_prev) ** 2 + (y_last - y_prev) ** 2)

    def export_kicad(self):
        radius_increment = self._global_diameter / (2 * self._spires * self._segments_per_spire)
        angle_step = 2 * math.pi / self._segments_per_spire
        angle_offset = -math.pi / 2 % angle_step

        angle = angle_offset
        radius = 0
        x_prev = self._center.x() + radius * math.cos(angle)
        y_prev = self._center.y() + radius * math.sin(angle)

        kicad_lines = []

        for i in range(self._spires * self._segments_per_spire):
            angle += angle_step
            radius += radius_increment

            x = self._center.x() + radius * math.cos(angle)
            y = self._center.y() + radius * math.sin(angle)

            kicad_lines.append(f"(segment (start {x_prev} {y_prev}) (end {x} {y}) (width {self._pen_width}))")

            x_prev = x
            y_prev = y

        return "\n".join(kicad_lines)
