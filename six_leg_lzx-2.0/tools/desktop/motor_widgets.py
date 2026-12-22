"""Lightweight Qt trajectory chart; no plotting dependency or hardware access."""
from collections import deque
from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import QWidget


class MotionPlot(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumHeight(155)
        self.preview = []
        self.trace = deque(maxlen=1200)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QColor('#f8fafc'))
        box = QRectF(52, 18, max(1, self.width()-75), max(1, self.height()-48))
        points = list(self.preview) + list(self.trace)
        if not points:
            p.setPen(QColor('#64748b'))
            p.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, '编辑目标后预览轨迹 · 不发送运动指令')
            return
        end = max(.5, max(t for t, _ in points))
        low, high = min(v for _, v in points)-2, max(v for _, v in points)+2
        for i in range(5):
            y = box.top()+box.height()*i/4
            p.setPen(QColor('#dce4ee'))
            p.drawLine(QPointF(box.left(), y), QPointF(box.right(), y))
            p.setPen(QColor('#64748b'))
            p.drawText(QRectF(0,y-9,46,18), Qt.AlignmentFlag.AlignRight, f'{high-(high-low)*i/4:.0f}°')
        p.drawText(QRectF(box.left(),box.bottom()+8,box.width(),20), Qt.AlignmentFlag.AlignLeft, '0 s')
        p.drawText(QRectF(box.left(),box.bottom()+8,box.width(),20), Qt.AlignmentFlag.AlignRight, f'{end:.1f} s')
        for series,color,style in ((self.preview,'#8b5cf6',Qt.PenStyle.DashLine),(self.trace,'#147dba',Qt.PenStyle.SolidLine)):
            p.setPen(QPen(QColor(color),2,style))
            previous = None
            for t,v in series:
                point = QPointF(box.left()+box.width()*t/end, box.bottom()-box.height()*(v-low)/(high-low))
                if previous is not None:
                    p.drawLine(previous,point)
                previous = point
