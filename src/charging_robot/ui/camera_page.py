"""Read-only ICP / V3 view. Nothing in this page opens the camera or calls ROS."""
from concurrent.futures import ThreadPoolExecutor
import math
from io import BytesIO
import os
from pathlib import Path
import socket
import struct
import time

from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W
from PIL import Image

ADDRESS = f'/run/user/{os.getuid()}/charge-robot-preview.sock'
HEADER = struct.Struct('!3sd?8f')
STAGES = {b'ICP': 'ICP  ·  相机预对准', b'V3\0': 'V3  ·  枪头预备位'}
COLORS = ('#ff5259', '#23e78d', '#4495ff')
MAX_AGE = .5


def latest_frame(sock):
    packet = None
    try:
        for _ in range(12):
            packet = sock.recv(256 * 1024)
    except BlockingIOError:
        pass
    except OSError:
        return None
    if not packet or len(packet) <= HEADER.size:
        return None
    stage, stamp, valid, *coords = HEADER.unpack_from(packet)
    if stage not in STAGES or not 0 <= time.time()-stamp < MAX_AGE:
        return None
    try:
        with Image.open(BytesIO(packet[HEADER.size:]), formats=['JPEG']) as image:
            if image.size != (640, 480) or image.mode != 'RGB':
                return None
            rgb = image.tobytes()
    except OSError:
        return None
    axes = None
    if valid and all(math.isfinite(v) and abs(v) < 1e5 for v in coords):
        axes = tuple(zip(coords[::2], coords[1::2]))
    return stamp, stage, rgb, axes


class CameraPage(W.QWidget):
    def __init__(self, offline=False):
        super().__init__()
        self.address = None if offline else ADDRESS
        self.sock = self.pending = self.frame = None
        self.decoder = ThreadPoolExecutor(max_workers=1, thread_name_prefix='camera-page')
        self.timer = C.QTimer(self)
        self.timer.setInterval(25)
        self.timer.timeout.connect(self.refresh)
        self.message = '等待 ICP 或 V3 画面'
        self.setMinimumSize(400, 255)
        self.setToolTip('只读预览。坐标轴表示当前帧的实测位姿，每轴长 35 mm。锁定状态以流程提示为准。')

    def showEvent(self, event):
        super().showEvent(event)
        if not self.address or self.sock is not None:
            return
        try:
            # The panel is a single instance. Remove only a previous socket in its private runtime.
            path = Path(self.address)
            if path.is_socket():
                path.unlink()
            sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            sock.setblocking(False)
            sock.bind(self.address)
        except OSError:
            self.message = '预览连接不可用，请返回工作台'
            return
        self.sock = sock
        self.message = '等待 ICP 或 V3 画面'
        self.timer.start()

    def hideEvent(self, event):
        self.stop()
        super().hideEvent(event)

    def stop(self):
        self.timer.stop()
        self.frame = self.pending = None
        if self.sock is not None:
            self.sock.close()
            self.sock = None
            try:
                Path(self.address).unlink(missing_ok=True)
            except OSError:
                pass

    def refresh(self):
        if self.pending is not None and self.pending.done():
            frame = self.pending.result()
            self.pending = None
            if frame and (self.frame is None or frame[0] > self.frame[0]):
                image = G.QImage(frame[2], 640, 480, 640*3, G.QImage.Format_RGB888).copy()
                self.frame = frame[0], frame[1], image, frame[3]
                self.update()
        if self.frame and not 0 <= time.time()-self.frame[0] < MAX_AGE:
            self.frame = None
            self.message = '暂无新画面'
            self.update()
        if self.pending is None:
            self.pending = self.decoder.submit(latest_frame, self.sock)

    def paintEvent(self, event):
        p = G.QPainter(self)
        p.setRenderHint(G.QPainter.Antialiasing)
        p.setRenderHint(G.QPainter.SmoothPixmapTransform)
        width, height = self.width(), self.height()
        frame = self.frame
        if frame and not 0 <= time.time()-frame[0] < MAX_AGE:
            frame = None
        ready = bool(frame and frame[3])

        # Keep the status and legend outside the full 4:3 image at every size.
        bar = max(30, min(40, height//13))
        scale = min(width/640, (height-bar)/480)
        left, top = (width-640*scale)/2, (height+bar-480*scale)/2
        rect = C.QRectF(left, top, 640*scale, 480*scale)
        p.fillRect(self.rect(), G.QColor('#171a1d'))
        p.fillRect(0, 0, width, bar, G.QColor('#2b3035'))

        def label(bounds, text, size, color, bold=False, align=C.Qt.AlignLeft):
            font = self.font()
            font.setPixelSize(size)
            font.setBold(bold)
            p.setFont(font)
            p.setPen(G.QColor(color))
            p.drawText(bounds, align | C.Qt.AlignVCenter, text)

        compact = width < 520
        pad, size = (10, 13) if compact else (14, 14)
        title = STAGES[frame[1]] if frame else '充电口相机'
        label(C.QRectF(pad, 0, 180, bar), title, size+1, '#f2f4f5', True)
        if not frame:
            label(C.QRectF(width-pad-110, 0, 110, bar), '只读预览', size, '#bec6cd', align=C.Qt.AlignRight)
            center = rect.center()
            self.draw_standby(p, rect)
            message = '暂无新画面' if self.frame else self.message
            label(C.QRectF(0, center.y()+6, width, 30), message, size+3, '#e3e7eb', True, C.Qt.AlignHCenter)
            label(C.QRectF(0, center.y()+37, width, 24), '仅接收识别画面，不单独启动相机',
                  size, '#aab3bc', align=C.Qt.AlignHCenter)
            return

        status = '本帧有位姿' if ready else '本帧无位姿'
        state_x = width-pad-5*size-16
        p.setPen(C.Qt.NoPen)
        p.setBrush(G.QColor('#76c9a1' if ready else '#a2abb2'))
        p.drawEllipse(C.QPointF(state_x, bar/2), 3.5, 3.5)
        label(C.QRectF(state_x+10, 0, width-state_x-10, bar), status, size, '#edf1f4')
        p.fillRect(state_x-16, bar//2-7, 1, 14, G.QColor('#565d64'))
        end = state_x-26
        if not compact:
            end -= 77
            label(C.QRectF(end, 0, 77, bar), '轴长 35 mm', 13, '#c1c8ce')
        step = 32 if compact else 38
        for i, (axis, color) in enumerate(zip('XYZ', COLORS)):
            x = end+(i-3)*step
            p.fillRect(x, bar//2-1, 11, 2, G.QColor(color))
            label(C.QRectF(x+15, 0, 15, bar), axis, size, '#e2e7ea', True)
        p.drawImage(rect, frame[2])
        if ready:
            p.setClipRect(rect)
            origin, *ends = [C.QPointF(left+u*scale, top+v*scale) for u, v in frame[3]]
            self.draw_axes(p, origin, ends, rect)

    def draw_standby(self, p, rect):
        # A seven-contact socket symbol, only shown when there is no image.
        p.save()
        p.setBrush(C.Qt.NoBrush)
        p.setPen(G.QPen(G.QColor('#535d66'), 1))
        for dx in (-1, 1):
            for dy in (-1, 1):
                corner = rect.center()+C.QPointF(dx*(rect.width()/2-14), dy*(rect.height()/2-14))
                p.drawLine(corner, corner-C.QPointF(dx*16, 0))
                p.drawLine(corner, corner-C.QPointF(0, dy*16))
        p.translate(rect.center()+C.QPointF(0, -36))
        p.setPen(G.QPen(G.QColor('#8c99a5'), 2))
        rim = G.QPainterPath()
        rim.arcMoveTo(-26, -26, 52, 52, 120)
        rim.arcTo(-26, -26, 52, 52, 120, 300)
        rim.closeSubpath()
        p.drawPath(rim)
        for x, y in ((-6,-10), (6,-10), (-13,1), (0,1), (13,1), (-6,12), (6,12)):
            p.drawEllipse(C.QPointF(x, y), 3.2, 3.2)
        p.restore()

    def draw_axes(self, p, origin, ends, rect):
        dark = G.QColor('#081422')
        badges = []
        for i, (end, color) in enumerate(zip(ends, COLORS)):
            line = C.QLineF(origin, end)
            length = line.length()
            angle = math.atan2(line.dy(), line.dx()) if length > 13 else (i-1)*2.1-.8
            unit = C.QPointF(math.cos(angle), math.sin(angle))
            if length > 1:
                for width, stroke in ((6, dark), (3, G.QColor(color))):
                    p.setPen(G.QPen(stroke, width, C.Qt.SolidLine, C.Qt.RoundCap))
                    p.drawLine(line)
                if length > 13:
                    base = end-unit*10
                    normal = C.QPointF(-unit.y(), unit.x())*5
                    p.setBrush(G.QColor(color))
                    p.setPen(G.QPen(dark, 1))
                    p.drawPolygon(G.QPolygonF([end, base+normal, base-normal]))
            center = end+unit*18
            center.setX(max(rect.left()+13, min(rect.right()-13, center.x())))
            center.setY(max(rect.top()+13, min(rect.bottom()-13, center.y())))
            badges.append((center, color))
        p.setBrush(G.QColor('white'))
        p.setPen(G.QPen(dark, 2))
        p.drawEllipse(origin, 4.5, 4.5)
        font = self.font()
        font.setPixelSize(14)
        font.setBold(True)
        p.setFont(font)
        for axis, (center, color) in zip('XYZ', badges):
            p.setPen(G.QPen(G.QColor(color), 2))
            p.setBrush(dark)
            p.drawEllipse(center, 11., 11.)
            p.setPen(G.QColor('white'))
            p.drawText(C.QRectF(center.x()-11, center.y()-11, 22, 22), C.Qt.AlignCenter, axis)
