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
        self.setMinimumSize(400, 340)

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
        p.fillRect(self.rect(), G.QColor('#0a141f'))
        def label(x, y, text, size=15, color='#dbe6f2', bold=False):
            font = self.font()
            font.setPixelSize(size)
            font.setBold(bold)
            p.setFont(font)
            p.setPen(G.QColor(color))
            p.drawText(x, y, text)
        wide = width > 930
        sidebar, band = (226, 0) if wide else (0, 48)
        pad = 10
        scale = min((width-sidebar-2*pad)/640, (height-2*pad-2*band)/480)
        left, top = (width-sidebar-640*scale)/2, (height-480*scale)/2
        rect = C.QRectF(left, top, 640*scale, 480*scale)
        frame = self.frame
        if frame and not 0 <= time.time()-frame[0] < MAX_AGE:
            frame = None
        ready = bool(frame and frame[3])
        title = STAGES[frame[1]] if frame else '等待视觉阶段'
        status = '本帧已定位' if ready else ('正在识别' if frame else '待机')
        state_color = '#56e2bf' if ready else '#ccd9e3'
        if wide:
            x = width-sidebar+17
            p.fillRect(width-sidebar, 0, sidebar, height, G.QColor('#142536'))
            label(x, 40, '充电口相机', 21, '#f0faf8', True)
            label(x, 75, title, 16, '#87adc5')
            p.setPen(C.Qt.NoPen)
            p.setBrush(G.QColor('#193d3d' if ready else '#23394b'))
            p.drawRoundedRect(C.QRectF(x, 94, 192, 36), 6, 6)
            label(x+13, 118, '●  '+status, 15, state_color, True)
            label(x, 177, '充电口坐标轴', 15, '#dbe6f2', True)
            label(x, 234, '各轴实际长度 35 mm', 13, '#9cb3c6')
            label(x, height-53, '只读画面  ·  按终端提示确认', 13, '#c6d5e3')
            label(x, height-27, '不显示机械臂规划轨迹', 13, '#9cb3c6')
        else:
            x = 14
            label(x, 31, title, 16, '#dbe6f2', True)
            label(width-130, 31, '●  '+status, 15, state_color, True)
            label(width-200, height-18, '只读画面  ·  不显示规划轨迹', 13, '#9cb3c6')
        for i, (axis, color) in enumerate(zip('XYZ', COLORS)):
            label(x+i*60, 207 if wide else height-18, '━ '+axis, 16, color, True)
        if not frame:
            p.setPen(G.QPen(G.QColor('#2e465b'), 1))
            p.setBrush(G.QColor('#101f2e'))
            p.drawRoundedRect(rect, 8, 8)
            p.setPen(G.QColor('#b5cada'))
            font = self.font()
            font.setPixelSize(18)
            p.setFont(font)
            p.drawText(rect.adjusted(0, -38, 0, 0), C.Qt.AlignCenter, self.message)
            font.setPixelSize(14)
            p.setFont(font)
            p.setPen(G.QColor('#89a4b9'))
            p.drawText(rect.adjusted(0, 36, 0, 0), C.Qt.AlignCenter, '仅在识别期间显示，不单独打开相机')
            return
        p.drawImage(rect, frame[2])
        if ready:
            p.setClipRect(rect)
            origin, *ends = [C.QPointF(left+u*scale, top+v*scale) for u, v in frame[3]]
            self.draw_axes(p, origin, ends, rect)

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
