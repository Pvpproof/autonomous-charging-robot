"""Visual elements of the control desk. No device access or control decisions."""
from functools import lru_cache
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W

# One stroke vocabulary for section identifiers and spatial operations.
PATHS = {
    'arm': 'M3 21h13M6 21v-3h7v3M9 18l-4-7m7 7-4-8 7-4m-2-3L5 7M8 9a2.5 2.5 0 1 0-5 0 2.5 2.5 0 0 0 5 0M18 5a2.5 2.5 0 1 0-5 0 2.5 2.5 0 0 0 5 0M17 7l2 4m-2-1-2 3 2 2m4-6 1 3-1 2',
    'base': 'M3 9l3-5h12l3 5v8H3zM3 9h18M5 17v3h3v-3m8 0v3h3v-3M6 13h2m8 0h2',
    'nav': 'M21 3l-7 18-3-8-8-3z',
    'map': 'M2.5 5l6-2 7 3 6-2v15l-6 2-7-3-6 2zM8.5 3v15m7-12v15',
    'scan': 'M8 3H3v5m13-5h5v5M3 16v5h5m8 0h5v-5M3 12h18M9 8h6m-6 8h6',
    'camera': 'M4 6h3l2-3h6l2 3h3q2 0 2 2v10q0 2-2 2H4q-2 0-2-2V8q0-2 2-2M16 13a4 4 0 1 0-8 0 4 4 0 0 0 8 0',
    'fit': 'M3 9V3h6m6 0h6v6m0 6v6h-6m-6 0H3v-6M8 8h8v8H8z',
    'drag': 'M12 2v20m-3-3 3 3 3-3M9 5l3-3 3 3M2 12h20m-3-3 3 3-3 3M5 9l-3 3 3 3',
    'log': 'M6 3h12q2 0 2 2v14q0 2-2 2H6q-2 0-2-2V5q0-2 2-2M8 8h8m-8 4h8m-8 4h4',
    'pin': 'M19.5 10c0 5-7.5 11.5-7.5 11.5S4.5 15 4.5 10a7.5 7.5 0 0 1 15 0M14.5 10a2.5 2.5 0 1 0-5 0 2.5 2.5 0 0 0 5 0',
    'cross': 'M12 2v4m0 12v4M2 12h4m12 0h4M20 12a8 8 0 1 0-16 0 8 8 0 1 0 16 0M13 12a1 1 0 1 0-2 0 1 1 0 1 0 2 0',
    'down': 'M5 9l7 7 7-7',
    'up': 'M5 15l7-7 7 7',
    'home': 'M3 11l9-8 9 8M5.5 9v11h5v-6h3v6h5V9',
    'plug': 'M9 3v5m6-5v5M5 8h14m-12 0v4a5 5 0 0 0 10 0V8m-5 9v4',
    'check': 'M4 12l5 5L20 6',
    'alert': 'M11 4q1-2 2 0l9 15q1 2-1.5 2h-17Q1 21 2 19zM12 9v5m0 3v.2',
    'info': 'M21 12a9 9 0 1 1-18 0 9 9 0 1 1 18 0M12 11v5m0-9v.1',
    'arrow': 'M4 12h16m-6-6 6 6-6 6',
    'return': 'M4 9h11a5 5 0 1 1 0 10H7M9 4 4 9l5 5',
    'play': 'M6 4l14 8L6 20z',
    'keyboard': 'M2 5h20v14H2zM6 9h.2m3.8 0h.2m3.8 0h.2m3.8 0h.2M6 12h.2m3.8 0h.2m3.8 0h.2m3.8 0h.2M8 15h8',
}


@lru_cache(maxsize=96)
def glyph(name, color, size=18):
    # Render at 2x once. All controls retain text labels on a Qt build without SVG.
    side = 2 * size
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{side}" height="{side}" viewBox="0 0 24 24">'
           f'<path d="{PATHS[name]}" fill="none" stroke="{color}" stroke-width="1.85" '
           'stroke-linecap="round" stroke-linejoin="round"/></svg>')
    pix = G.QPixmap()
    pix.loadFromData(svg.encode(), 'SVG')
    pix.setDevicePixelRatio(2)
    return pix


def icon_label(name, color='#30455f', size=18):
    label = W.QLabel()
    label.setPixmap(glyph(name, color, size))
    label.setFixedSize(size, size)
    return label


def decorate(button, name, color='#37495d', size=16):
    icon = G.QIcon(glyph(name, color, size))
    icon.addPixmap(glyph(name, '#8996a5', size), G.QIcon.Disabled)
    button.setIcon(icon)
    button.setIconSize(C.QSize(size, size))


def disclosure(label, body):
    b = W.QPushButton(label)
    b.setProperty('role', 'disclosure')
    b.setCheckable(True)
    decorate(b, 'down', size=14)
    b.toggled.connect(body.setVisible)
    b.toggled.connect(lambda on: decorate(b, 'up' if on else 'down', size=14))
    body.hide()
    return b


def tag(widget, kind):
    """Set a Qt style property only when its visible state changes."""
    if widget.property('tone') != kind:
        widget.setProperty('tone', kind)
        widget.style().unpolish(widget)
        widget.style().polish(widget)
        widget.update()


def line(vertical=False):
    rule = W.QFrame()
    rule.setObjectName('rule')
    if vertical:
        rule.setFixedWidth(1)
    else:
        rule.setFixedHeight(1)
    return rule


class Reading(W.QFrame):
    """One read-only header value, with a fixed allocation as readings change."""
    def __init__(self, caption):
        super().__init__()
        self.setObjectName('reading')
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(12, 0, 2, 0)
        layout.setSpacing(0)
        label = W.QLabel(caption)
        label.setObjectName('caption')
        self.value = W.QLabel('—')
        self.value.setObjectName('readingValue')
        layout.addWidget(label)
        layout.addWidget(self.value)

    def show_value(self, value, tone=''):
        if self.value.text() != value:
            self.value.setText(value)
        tag(self.value, tone)


class StationDelegate(W.QStyledItemDelegate):
    """Keep the model's name intact, even if the label needs elision."""
    def sizeHint(self, option, index):
        return C.QSize(60, max(27, option.fontMetrics.height()+7))

    def paint(self, painter, option, index):
        painter.save()
        rect = option.rect
        selected = bool(option.state & W.QStyle.State_Selected)
        if selected or option.state & W.QStyle.State_MouseOver:
            painter.fillRect(rect, G.QColor('#e6effe' if selected else '#f3f6fa'))
        ink = '#144fb4' if selected else '#344455'
        text_rect = rect.adjusted(33, 0, -31, 0)
        painter.drawPixmap(rect.left()+9, rect.center().y()-7, glyph('pin', ink, 16))
        painter.setPen(G.QColor(ink))
        font = option.font
        font.setBold(selected)
        painter.setFont(font)
        name = painter.fontMetrics().elidedText(str(index.data()), C.Qt.ElideRight, text_rect.width())
        painter.drawText(text_rect, C.Qt.AlignVCenter | C.Qt.AlignLeft, name)
        if selected:
            painter.drawPixmap(rect.right()-25, rect.center().y()-7, glyph('check', ink, 16))
        if option.state & W.QStyle.State_HasFocus:
            painter.setPen(G.QPen(G.QColor('#4979d1'), 1, C.Qt.DotLine))
            painter.drawRect(rect.adjusted(1, 1, -1, -1))
        painter.restore()


STYLE = """
QMainWindow, QWidget {font-family:"Noto Sans CJK SC"; font-size:14px; color:#233143;}
QWidget#desk {background:#e9edf1;}
QFrame#mast {background:#202a36;}
QFrame#mast QLabel {color:#f1f5fa;}
QLabel#identity {font-size:21px;font-weight:700;}
QLabel#mark {background:#2b61cf; border-radius:6px;}
QFrame#mast QLabel#phase {color:#c5cfdc;font-size:13px;}
QFrame#mast QLabel#phase[tone="warn"] {color:#ffd797;}
QFrame#reading {border:0; border-left:1px solid #445160; margin:5px 0;}
QFrame#mast QLabel#caption {color:#c1cad5;font-size:13px;}
QFrame#mast QLabel#readingValue {font-size:16px; font-weight:600;}
QFrame#mast QLabel#readingValue[tone="live"] {color:#92e1bb;}
QFrame#mast QLabel#readingValue[tone="warn"] {color:#ffce80;}
QPushButton#stopBase {background:#bc2b30;color:white;border:2px solid #e65b5c;
    font-size:22px;font-weight:bold;border-radius:5px;padding:0;min-height:60px;}
QPushButton#stopBase:hover {background:#d63b39;}
QPushButton#stopBase:pressed {background:#9d2225;}
QPushButton#stopBase:focus {border:2px solid #fff2ed;}
QFrame#strip {background:#ffffff; border-bottom:1px solid #ccd4de;}
QLabel#baseNote {color:#1e3e62;font-weight:600;}
QLabel#stopNote {color:#47566a;}
QLabel#stopNote[tone="warn"] {color:#903b11; font-weight:bold;}
QFrame#pane {background:white;border:1px solid #d1d8df;border-radius:6px;}
QFrame#sectionHead {border-bottom:1px solid #dce2e8;}
QLabel#sectionTitle {font-size:17px;font-weight:bold;color:#1c293b;}
QLabel#model {color:#61728a;font-family:"DejaVu Sans";font-size:12px;letter-spacing:1px;font-weight:600;}
QFrame#rule {background:#dce2e8;border:none;}
QScrollArea, QScrollArea>QWidget>QWidget, QAbstractScrollArea#panelScroll {background:white;border:none;}
QScrollBar:vertical {background:#f0f3f6;width:7px;margin:0;}
QScrollBar::handle:vertical {background:#aeb8c5;border-radius:3px;min-height:26px;}
QScrollBar::handle:vertical:hover {background:#8190a2;}
QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical {height:0;}
QScrollBar::add-page:vertical,QScrollBar::sub-page:vertical {background:none;}
QScrollBar:horizontal {background:#f0f3f6;height:7px;margin:0;}
QScrollBar::handle:horizontal {background:#aeb8c5;border-radius:3px;min-width:26px;}
QScrollBar::handle:horizontal:hover {background:#8190a2;}
QScrollBar::add-line:horizontal,QScrollBar::sub-line:horizontal {width:0;}
QScrollBar::add-page:horizontal,QScrollBar::sub-page:horizontal {background:none;}
QGroupBox {border:none;border-top:1px solid #e0e5ea; margin-top:5px;padding:29px 0 0;
    font-size:14px;color:#192d43;font-weight:bold;}
QGroupBox::title {subcontrol-origin:margin;subcontrol-position:top left;padding:9px 0 0;}
QLabel[role="detail"] {font-size:13px;color:#536479;}
QLabel#position {font-size:14px;color:#3c5066;}
QLabel#selectedStation {color:#1a53b8;font-size:14px;font-weight:bold;}
QLabel[role="alert"] {color:#893e0d;background:#fff2df;padding:5px 7px; border-radius:3px;}
QLabel[role="warning"] {color:#983d18;font-size:13px;}
QLabel[role="notice"] {color:#294569;font-size:13px;background:#f1f5fa; padding:5px 7px; border-radius:3px;}
QLabel#lockStatus {font-size:14px; font-weight:600; padding:5px 4px; border-radius:3px;}
QLabel#lockStatus[tone="quiet"] {color:#40556a;background:#eef2f6;}
QLabel#lockStatus[tone="good"] {color:#11603c;background:#e2f4eb;}
QLabel#lockStatus[tone="danger"] {color:#9c1b24;background:#fce6e6;}
QLabel#lockStatus[tone="warn"] {color:#8b440d;background:#fff1dd;}
QLabel#lockStatus[tone="active"] {color:#1e4fa9;background:#e7efff;}
QPushButton {background:#fff; border:1px solid #c6d0db; border-radius:4px; padding:5px 6px;
    min-height:21px; font-size:14px; color:#203245;}
QPushButton:hover {background:#edf3fc;border-color:#8ba6c7;}
QPushButton:pressed {background:#dce7f7;}
QPushButton[primary=true] {background:#2159bf;color:white;border-color:#2159bf;font-weight:600;}
QPushButton[primary=true]:hover {background:#174da9;border-color:#174da9;}
QPushButton[primary=true]:pressed {background:#133c83;}
QPushButton[role="soft"] {color:#1b4da9;background:#edf3ff;border-color:#bfd2ef;}
QPushButton[role="soft"]:hover {background:#e1ecff;border-color:#819fce;}
QPushButton[role="warn"]:enabled {color:#8b4005;background:#fff4e4;border-color:#e4ba89;font-weight:bold;}
QPushButton[role="warn"]:enabled:hover {background:#fbe3c1;}
QPushButton[tone="unsaved"]:enabled {color:#86420b;background:#fff2de;border-color:#dfb27c;}
QPushButton[role="cancel"]:enabled {color:#ae2a32;border-color:#dba2a6;}
QPushButton[role="cancel"]:enabled:hover {background:#fff1f2;}
QPushButton:disabled, QPushButton[primary=true]:disabled, QPushButton[role="soft"]:disabled {
    color:#798694;background:#f2f4f7;border-color:#dce2e9;font-weight:normal;}
QPushButton[role="disclosure"] {border-color:transparent;background:#f5f7f9;color:#4a5c72;}
QPushButton[role="disclosure"]:hover,QPushButton[role="disclosure"]:checked {color:#164eae;background:#e9f0fa;}
QPushButton[role="tool"] {background:transparent;color:#344965;border:none; padding:4px 5px;}
QPushButton[role="tool"]:hover,QPushButton[role="tool"]:checked {background:#e6edf6;color:#164eae;}
QPushButton[role="tab"] {background:transparent;border:none;border-bottom:3px solid transparent;
    color:#526174;border-radius:0; padding:7px 12px;}
QPushButton[role="tab"]:hover {background:#f3f6fb;}
QPushButton[role="tab"][tone="active"] {color:#1a53b8;border-bottom-color:#2159bf;font-weight:bold;}
QPushButton:focus, QPushButton[primary=true]:focus, QPushButton[role="disclosure"]:focus,
QPushButton[role="tab"]:focus,QPushButton[role="tool"]:focus {outline:none;border:1px solid #4875d3;}
QLineEdit, QDoubleSpinBox, QComboBox,QListWidget,QPlainTextEdit {
    background:#ffffff;border:1px solid #c9d2dd;border-radius:4px;padding:4px 6px;
    selection-background-color:#225bc3;selection-color:#fff;}
QLineEdit:focus,QDoubleSpinBox:focus,QComboBox:focus,QListWidget:focus,QPlainTextEdit:focus {border-color:#5382cb;}
QComboBox QAbstractItemView {background:white;selection-background-color:#2059c6;selection-color:#fff;}
QListWidget {padding:1px;}
QPlainTextEdit#events {font-family:"Noto Sans CJK SC";font-size:13px;color:#344760;}
QToolTip {background:white;color:#263547;border:1px solid #98a7ba;padding:5px;}
QDialog, QMessageBox {background:#f7f8fa;}
QDialog QPushButton {padding-left:13px;padding-right:13px;}
/* Keep affirmative to the left of cancel, with the existing No default. */
QDialogButtonBox {button-layout:0;}
QFileDialog QDialogButtonBox {qproperty-orientation:Horizontal;}
"""
