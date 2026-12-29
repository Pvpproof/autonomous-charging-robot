import math
from PyQt5 import QtCore, QtGui, QtWidgets
from charging_robot.navigation.wall_band import rectangles


SOCKET = '#7844b7'
DOCK = '#2059c6'
POSE = '#13784d'
INITIAL = '#d6950b'
TARGET = '#c63631'


def scale_bar(pixels_per_metre):
    """1, 2 or 5 units per division, always in map metres before formatting."""
    limit = 112 / pixels_per_metre
    unit = 10 ** math.floor(math.log10(limit))
    metres = max(n * unit for n in (1, 2, 5) if n * unit <= limit)
    label = f'{metres:g} m' if metres >= 1 else f'{metres * 100:g} cm'
    return metres * pixels_per_metre, label


class MapCanvas(QtWidgets.QGraphicsView):
    poseDrawn=QtCore.pyqtSignal(str,float,float,float)
    operationCanceled=QtCore.pyqtSignal()
    cursorWorld=QtCore.pyqtSignal(float,float)
    def __init__(self):
        super().__init__()
        self.setScene(QtWidgets.QGraphicsScene(self));self.setBackgroundBrush(QtGui.QColor('#edf1f5'))
        self.setRenderHint(QtGui.QPainter.Antialiasing)
        self.setTransformationAnchor(self.AnchorUnderMouse)
        self.setDragMode(self.ScrollHandDrag);self.setMouseTracking(True)
        self.document=None;self.image_item=None;self.overlays=[];self.preview=None
        self.wall_item=None
        self._labels = []
        self._reserved = []
        self._track = QtGui.QPainterPath()
        self._layout_key = None
        self._static_overlay = None
        self._font = QtGui.QFont('Noto Sans CJK SC')
        self._font.setPixelSize(13)
        self._text_cache = {}
        self.mode=None;self.anchor=None;self.pan_position=None
        self.setMinimumSize(480,380)

    def set_document(self,doc,fit=True):
        self.document=doc
        self._static_overlay = None
        if self.wall_item:
            self.scene().removeItem(self.wall_item);self.wall_item=None
        if self.image_item:self.scene().removeItem(self.image_item)
        if doc is None:
            self.image_item=None
            self.draw([],-1)
            return
        rgb=doc.rgb
        image=QtGui.QImage(rgb.data,doc.width,doc.height,rgb.strides[0],QtGui.QImage.Format_RGB888).copy()
        self.image_item=self.scene().addPixmap(QtGui.QPixmap.fromImage(image));self.image_item.setZValue(-10)
        t=QtGui.QTransform();t.translate(doc.origin[0],-doc.origin[1]);t.rotate(-math.degrees(doc.origin[2]))
        t.scale(doc.resolution,doc.resolution);t.translate(0,-doc.height)
        self.image_item.setTransform(t)
        # The scene is already in map metres, with Y pointing down on screen.
        band=QtGui.QPainterPath()
        band.setFillRule(QtCore.Qt.WindingFill)
        for x0,y0,x1,y1 in rectangles(doc.fingerprint) if doc.fingerprint else ():
            band.addRect(x0,-y1,x1-x0,y1-y0)
        if not band.isEmpty():
            pen=QtGui.QPen(QtGui.QColor('#c34a09'),1);pen.setCosmetic(True)
            self.wall_item=self.scene().addPath(band.simplified(),pen,QtGui.QBrush(QtGui.QColor(255,133,17,160)))
            self.wall_item.setZValue(-5)
            self.wall_item.setAcceptedMouseButtons(QtCore.Qt.NoButton)
            self.wall_item.setToolTip('短墙向通道扩展 5 cm · 仅用于导航，原路返程不绕障')
        self.scene().setSceneRect(self.image_item.sceneBoundingRect().adjusted(-.3,-.3,.3,.3))
        if fit:self.fit_map()

    def fit_map(self):
        if self.image_item:self.fitInView(self.image_item.sceneBoundingRect().adjusted(-.3,-.3,.3,.3),QtCore.Qt.KeepAspectRatio)

    def scrollContentsBy(self, dx, dy):
        super().scrollContentsBy(dx, dy)
        # The ruler is pinned to the viewport, so it cannot scroll with cached pixels.
        self.viewport().update()

    def _empty_view(self, painter, bounds):
        painter.translate(bounds.center())
        painter.setPen(QtCore.Qt.NoPen)
        painter.setBrush(QtGui.QColor('#d1e1f5'))
        painter.drawPolygon(QtGui.QPolygon([QtCore.QPoint(x, y) for x, y in
            [(-8,-43),(8,-37),(8,-5),(-8,-11)]]))
        painter.setBrush(QtCore.Qt.NoBrush)
        painter.setPen(QtGui.QPen(QtGui.QColor('#587394'), 1.7, QtCore.Qt.SolidLine,
                                  QtCore.Qt.RoundCap, QtCore.Qt.RoundJoin))
        painter.drawPolygon(QtGui.QPolygon([QtCore.QPoint(x, y) for x, y in
            [(-24,-37),(-8,-43),(8,-37),(24,-43),(24,-11),(8,-5),(-8,-11),(-24,-5)]]))
        painter.drawLine(-8,-43,-8,-11)
        painter.drawLine(8,-37,8,-5)
        painter.setPen(QtGui.QColor('#354861'))
        title = QtGui.QFont(self._font)
        title.setPixelSize(16)
        title.setBold(True)
        painter.setFont(title)
        painter.drawText(QtCore.QRect(-160,6,320,26), QtCore.Qt.AlignCenter, '暂无地图')
        painter.setFont(self._font)
        painter.setPen(QtGui.QColor('#55687f'))
        painter.drawText(QtCore.QRect(-175,34,350,24), QtCore.Qt.AlignCenter,
                         '加载已保存的地图，或在建图时查看实时画面')

    @staticmethod
    def _place_label(anchor, width, side, bounds, occupied, wall, track):
        left, right = anchor.x()-18, anchor.x()+18
        for area in occupied:
            if area.contains(anchor):
                left, right = min(left, area.left()-7), max(right, area.right()+7)
        # Prefer a short leader. When dense, avoid the wall strip and other labels first.
        best_score = math.inf
        for row in (0,-1,1,-2,2,-3,3,-4,4):
            y = max(4,min(round(anchor.y())-12+30*row,bounds.height()-28))
            for direction, inset in ((side,0), (-side,0), (side,6), (-side,6)):
                x = right-inset if direction > 0 else left-width+inset
                tag = QtCore.QRectF(max(4,min(round(x),bounds.width()-width-4)), y, width, 24)
                edge = QtCore.QPointF(max(tag.left(),min(anchor.x(),tag.right())),
                                     max(tag.top()+5,min(anchor.y(),tag.bottom()-5)))
                span = QtCore.QRectF(edge,anchor).normalized().adjusted(-1,-1,1,1)
                score = (100 * tag.intersects(wall) + 4 * sum(tag.intersects(a) for a in occupied)
                         + 2 * span.intersects(wall) + track.intersects(tag))
                if score < best_score:
                    best, best_score = (tag,QtCore.QLineF(edge,anchor)), score
                if score == 0:
                    return best
        return best

    def _layout_labels(self, bounds, transform, ruler):
        """Lay out screen-space callouts. The underlying world points never move."""
        occupied = [transform.mapRect(r).adjusted(-6,-6,6,6) for r in self._reserved]
        wall = QtCore.QRectF()
        if self.wall_item:
            wall = transform.mapRect(self.wall_item.path().boundingRect()).adjusted(-4,-4,4,4)
        track = transform.map(self._track)
        for x, y in ((10,bounds.height()-36), (bounds.width()-ruler.width()-10,bounds.height()-36),
                     (10,10), (bounds.width()-ruler.width()-10,10)):
            ruler.moveTo(x, y)
            if not any(ruler.intersects(a) for a in [wall]+occupied) and not track.intersects(ruler):
                break
        occupied.append(ruler)
        limit = int(bounds.width() * .45)
        cache = {}
        self._tags = []
        for point, value, color, selected, side in self._labels:
            anchor = transform.map(point)
            if not bounds.contains(anchor):
                continue
            # Reuse shaped Chinese text while live pose and scan positions change.
            text = self._text_cache.get((value,limit))
            if text is None:
                metrics = QtGui.QFontMetrics(self._font)
                text = QtGui.QStaticText(metrics.elidedText(value, QtCore.Qt.ElideMiddle, limit))
                text.setTextFormat(QtCore.Qt.PlainText)
                text.prepare(QtGui.QTransform(), self._font)
            cache[value,limit] = text
            tag, line = self._place_label(anchor, math.ceil(text.size().width())+16,
                                          side, bounds, occupied, wall, track)
            occupied.append(tag.adjusted(-3,-3,3,3))
            self._tags.append((line, tag, text, color, selected))
        self._text_cache = cache

    def drawForeground(self, painter, rect):
        painter.save()
        painter.resetTransform()
        bounds = QtCore.QRectF(self.viewport().rect())
        if self.image_item is None and not self.overlays:
            self._empty_view(painter, bounds)
            painter.restore()
            return
        transform = self.viewportTransform()
        length, value = scale_bar(transform.m11())
        key = (bounds, transform, self._labels, self._reserved, self.wall_item, self._track)
        if self._layout_key != key:
            self._ruler = QtCore.QRectF(10,bounds.bottom()-36,length+64,26)
            self._layout_labels(bounds, transform, self._ruler)
            self._layout_key = key
        painter.setFont(self._font)
        for line, _, _, color, _ in self._tags:
            if line.length() > 5:
                painter.setPen(QtGui.QPen(QtGui.QColor(color), 1))
                painter.drawLine(QtCore.QLineF(line.p1(),line.pointAt(1-5/line.length())))
        for _, tag, text, color, selected in self._tags:
            ink = QtGui.QColor(color)
            painter.setBrush(ink if selected else QtGui.QColor(255,255,255,244))
            painter.setPen(ink if selected else ink.lighter(155))
            painter.drawRoundedRect(tag, 3, 3)
            painter.setPen(QtCore.Qt.white if selected else ink)
            painter.drawStaticText(round(tag.left())+8, round(tag.center().y()-text.size().height()/2), text)
        painter.translate(self._ruler.topLeft())
        painter.setBrush(QtGui.QColor(255,255,255,231))
        painter.setPen(QtCore.Qt.NoPen)
        painter.drawRoundedRect(QtCore.QRectF(0,0,length+64,26), 3, 3)
        painter.setPen(QtGui.QPen(QtGui.QColor('#314459'), 1.5))
        painter.drawLine(QtCore.QLineF(9,16,9+length,16))
        for i in (0,.5,1):
            x = 9 + length*i
            painter.drawLine(QtCore.QLineF(x,12 if i == .5 else 9,x,16))
        painter.drawText(QtCore.QRectF(13+length,0,48,26), QtCore.Qt.AlignCenter, value)
        painter.restore()

    def wheelEvent(self,event):
        factor=1.2 if event.angleDelta().y()>0 else 1/1.2
        if 1 < self.transform().m11()*factor < 3000:self.scale(factor,factor)
    def tool(self,mode):
        self.mode=mode;self.anchor=None;self.pan_position=None;self.clear_preview()
        self.setDragMode(self.NoDrag if mode else self.ScrollHandDrag)
        self.viewport().setCursor(QtCore.Qt.CrossCursor if mode else QtCore.Qt.OpenHandCursor)
    def clear_preview(self):
        if self.preview:self.scene().removeItem(self.preview);self.preview=None
    def world(self,event):
        p=self.mapToScene(event.pos());return p.x(),-p.y()
    def mousePressEvent(self,event):
        if event.button()==QtCore.Qt.RightButton:
            self.tool(None);self.operationCanceled.emit();event.accept();return
        if event.button()==QtCore.Qt.MiddleButton:
            self.anchor=None;self.clear_preview();self.pan_position=event.pos()
            self.viewport().setCursor(QtCore.Qt.ClosedHandCursor);event.accept();return
        if self.mode and event.button()==QtCore.Qt.LeftButton:
            x,y=self.world(event)
            if self.document and self.document.contains(x,y):self.anchor=(x,y)
            return
        super().mousePressEvent(event)
    def mouseMoveEvent(self,event):
        if self.pan_position is not None:
            delta=event.pos()-self.pan_position;self.pan_position=event.pos()
            self.horizontalScrollBar().setValue(self.horizontalScrollBar().value()-delta.x())
            self.verticalScrollBar().setValue(self.verticalScrollBar().value()-delta.y())
            event.accept();return
        x,y=self.world(event);self.cursorWorld.emit(x,y)
        if self.mode and self.anchor:
            self.clear_preview();a,b=self.anchor
            pen=QtGui.QPen(QtGui.QColor('#fbbf24'),2);pen.setCosmetic(True)
            self.preview=self.scene().addLine(a,-b,x,-y,pen)
        else:super().mouseMoveEvent(event)
    def mouseReleaseEvent(self,event):
        if event.button()==QtCore.Qt.MiddleButton:
            self.pan_position=None
            self.viewport().setCursor(QtCore.Qt.CrossCursor if self.mode else QtCore.Qt.OpenHandCursor)
            event.accept();return
        if self.mode and self.anchor and event.button()==QtCore.Qt.LeftButton:
            x,y=self.world(event);a,b=self.anchor;mode=self.mode
            # Heading tools require a meaningful drag; a click does not silently set yaw=0.
            if mode not in ('socket','new_station') and math.hypot(x-a,y-b)<.03:
                self.anchor=None;self.clear_preview();return
            yaw=0. if mode=='new_station' and math.hypot(x-a,y-b)<.03 else math.atan2(y-b,x-a);self.tool(None)
            self.poseDrawn.emit(mode,a,b,yaw);return
        super().mouseReleaseEvent(event)

    def draw(self,stations,selected,pose=None,scan=(),path=(),target=None,initial=None,assisted=False):
        # Static map pages receive the same five updates per second as live views.
        # Snapshot only editable annotations; live sensor data always goes through.
        static = None
        if pose is None and not scan and not path:
            points = [(s['name'], dict(s['socket'] or {}), dict(s['pre_dock'] or {})) for s in stations]
            static = (points, selected, tuple(target or ()), tuple(initial or ()), assisted)
            if static == self._static_overlay:
                return
        self._static_overlay = static
        for item in self.overlays:self.scene().removeItem(item)
        self.overlays=[]
        labels, reserved = [], []
        def line(a,b,color,width=2,dash=False):
            pen=QtGui.QPen(QtGui.QColor(color),width);pen.setCosmetic(True)
            pen.setCapStyle(QtCore.Qt.RoundCap)
            if dash:pen.setStyle(QtCore.Qt.DashLine)
            item=self.scene().addLine(a[0],-a[1],b[0],-b[1],pen);self.overlays.append(item)
        def arrow(p,color,label,active=False,side=-1):
            x,y,angle=p
            tip=(x+.5*math.cos(angle),y+.5*math.sin(angle))
            line((x,y),tip,color,3)
            for sign in (-1,1):
                line(tip,(tip[0]-.12*math.cos(angle+sign*.5),tip[1]-.12*math.sin(angle+sign*.5)),color,3)
            point = QtCore.QPointF(x,-y)
            reserved.append(QtCore.QRectF(point,QtCore.QPointF(tip[0],-tip[1])).normalized())
            if label:
                labels.append((point,label,'#895b04' if color == INITIAL else color,active,side))
        track = QtGui.QPainterPath()
        if len(path)>1:
            track.moveTo(path[0][0],-path[0][1])
            for x,y in path[1:]:track.lineTo(x,-y)
            pen=QtGui.QPen(QtGui.QColor('#0785aa'),2);pen.setCosmetic(True)
            self.overlays.append(self.scene().addPath(track,pen))
        if scan:
            p=QtGui.QPainterPath()
            for x,y in scan:p.addEllipse(QtCore.QPointF(x,-y),.018,.018)
            self.overlays.append(self.scene().addPath(p,QtGui.QPen(QtCore.Qt.NoPen),QtGui.QBrush(QtGui.QColor('#ee6e12'))))
        for i,station in enumerate(stations):
            socket,dock=station['socket'],station['pre_dock'];name=station['name']
            if socket:
                x,y=socket['x_m'],socket['y_m']
                line((x-.08,y-.08),(x+.08,y+.08),SOCKET,3)
                line((x-.08,y+.08),(x+.08,y-.08),SOCKET,3)
                labels.append((QtCore.QPointF(x,-y),name+' · 充电口',SOCKET,i==selected,1))
                reserved.append(QtCore.QRectF(x-.08,-y-.08,.16,.16))
            if dock:
                arrow((dock['x_m'],dock['y_m'],dock['yaw_rad']),DOCK,name+' · 预停靠',i==selected,-1 if socket else 1)
            if socket and dock:line((socket['x_m'],socket['y_m']),(dock['x_m'],dock['y_m']),SOCKET,1,True)
        labels.sort(key=lambda entry: entry[0].y())
        if pose:
            x,y,a=pose;c,s=math.cos(a),math.sin(a)
            corners=[(-.15,-.38),(.67,-.38),(.67,.38),(-.15,.38)]
            poly=QtGui.QPolygonF([QtCore.QPointF(x+c*u-s*v,-(y+s*u+c*v)) for u,v in corners])
            reserved.append(poly.boundingRect())
            pen=QtGui.QPen(QtGui.QColor('#007c99' if assisted else POSE),2);pen.setCosmetic(True)
            brush=QtGui.QColor(0,176,212,85) if assisted else QtGui.QColor(34,197,94,85)
            self.overlays.append(self.scene().addPolygon(poly,pen,QtGui.QBrush(brush)))
            arrow(pose,'#00607a' if assisted else POSE,'修正预览' if assisted else '底盘')
        if target:arrow(target,TARGET,'导航目标',side=1)
        if initial:
            x,y,a=initial;c,s=math.cos(a),math.sin(a)
            corners=[(-.15,-.38),(.67,-.38),(.67,.38),(-.15,.38)]
            points=[(x+c*u-s*v,y+s*u+c*v) for u,v in corners]
            reserved.append(QtGui.QPolygonF([QtCore.QPointF(x,-y) for x,y in points]).boundingRect())
            for start,end in zip(points,points[1:]+points[:1]):line(start,end,INITIAL,2,True)
            arrow(initial,'#bd7700' if assisted else INITIAL,'' if assisted else '初始位姿')
        if self._labels != labels or self._reserved != reserved or self._track != track:
            self._labels, self._reserved, self._track = labels, reserved, track
            self.viewport().update()
