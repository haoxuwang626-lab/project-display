#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
from PyQt5.QtWidgets import QApplication, QMainWindow, QGraphicsView, QGraphicsScene
from PyQt5.QtGui import QPainter, QColor
from PyQt5.QtCore import Qt, QPointF
from shapes import Circle, Spiral

class NonEditableCanvas(QGraphicsView):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.scene = QGraphicsScene(self)
        self.setScene(self.scene)
        self.setRenderHint(QPainter.Antialiasing)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setInteractive(False)  # Rendre la surface non éditable

        self.circles = []
        self.spirals = []
        self.draw_objects()

    def draw_objects(self):
        self.scene.clear()
        self.draw_circles()
        self.draw_spirals()

    def draw_circles(self):
        for circle in self.circles:
            circle.draw(self.scene)

    def draw_spirals(self):
        for spiral in self.spirals:
            spiral.draw_spiral(self.scene)

    def add_circle(self, circle):
        self.circles.append(circle)
        self.draw_objects()

    def add_spiral(self, spiral):
        self.spirals.append(spiral)
        self.draw_objects()

    def resizeEvent(self, event):
        self.scene.setSceneRect(0, 0, self.width(), self.height())
        self.draw_objects()
        super().resizeEvent(event)

    def export_to_kicad(self, filename="kicadexport.kicad_pcb"):
        pcb = []

        pcb.append(
            "(kicad_pcb (version 20211014) (generator python-script)\n"
            "  (general (thickness 1.6))\n"
            "  (layers\n"
            "    (0 F.Cu signal)\n"
            "    (31 B.Cu signal)\n"
            "  )\n"
            "  (setup\n"
            "    (last_trace_width 0.25)\n"
            "    (trace_clearance 0.2)\n"
            "  )\n"
        )

        # 插入你已有的 via / segment
        for circle in self.circles:
            pcb.append("  " + circle.export_kicad())

        for spiral in self.spirals:
            for line in spiral.export_kicad().splitlines():
                pcb.append("  " + line)

        pcb.append(")")

        with open(filename, "w") as f:
            f.write("\n".join(pcb))


if __name__ == '__main__':
    app = QApplication(sys.argv)

    window = QMainWindow()
    canvas = NonEditableCanvas()

    # Maximiser la fenêtre
    window.showMaximized()

    # Ajouter une spirale
    spiral1 = Spiral(center=QPointF(300, 300), spires=16, segments_per_spire=8, global_diameter=600)
    canvas.add_spiral(spiral1)

    # Ajouter un cercle au centre de la spirale
    center_circle1 = Circle(center=QPointF(300, 300), diameter=10)
    canvas.add_circle(center_circle1)

    # Ajouter un cercle à la fin de la première spirale
    end_circle1 = Circle(center=spiral1.endPoint(), diameter=10)
    canvas.add_circle(end_circle1)

    # Calculer la position de la deuxième spirale
    #last_segment_length = spiral1.last_segment_length()
    spiral2_center = QPointF(800 + 30, 300)

    # Ajouter la deuxième spirale alignée à droite de la première
    spiral2 = Spiral(center=spiral2_center, spires=10, segments_per_spire=3, global_diameter=600)
    #canvas.add_spiral(spiral2)

    # Ajouter un cercle au centre de la deuxième spirale
    center_circle2 = Circle(center=spiral2_center, diameter=10)
    #canvas.add_circle(center_circle2)

    # Ajouter un cercle à la fin de la deuxième spirale
    end_circle2 = Circle(center=spiral2.endPoint(), diameter=10)
    #canvas.add_circle(end_circle2)


    # Calculer la position de la troisième spirale
    # last_segment_length = spiral2.last_segment_length()
    spiral3_center = QPointF(300, 300)
    
    # Ajouter la troisième spirale alignée à droite de la première
    spiral3 = Spiral(center=spiral3_center, spires=16, segments_per_spire=40, global_diameter=600, color=QColor(150, 100, 100, 100))
    #canvas.add_spiral(spiral3)

    # Ajouter un cercle au centre de la troisième spirale
    center_circle3 = Circle(center=spiral3_center, diameter=10)
    #canvas.add_circle(center_circle3)

    # Ajouter un cercle à la fin de la troisième spirale
    end_circle3 = Circle(center=spiral3.endPoint(), diameter=10)
    #canvas.add_circle(end_circle3)

    

    # Exporter vers KiCad
    canvas.export_to_kicad()

    window.setCentralWidget(canvas)

    sys.exit(app.exec_())
