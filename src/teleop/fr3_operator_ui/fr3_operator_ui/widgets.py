"""Widgets dibujados a mano (PyQt5) para la interfaz del operador."""
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPainter, QPainterPath, QPen
from PyQt5.QtWidgets import QFrame, QLabel, QSizePolicy, QVBoxLayout, QWidget

# ---------------------------------------------------------------- paleta
BG = "#0e151d"
PANEL = "#16202b"
PANEL_2 = "#1c2834"
BORDER = "#283646"
TEXT = "#e9eff5"
MUTED = "#93a3b5"
OK = "#2fbf71"
WARN = "#f0a92e"
ERR = "#ef5350"
INFO = "#5b9bf0"

PHASE_COLORS = {
    "NO_COMM": "#c2410c",
    "NOT_READY": "#475569",
    "PAUSED": "#2563c9",
    "ACTIVE_IDLE": "#0f8f86",
    "ACTIVE_MOVING": "#1f9d55",
    "FAULT": "#c62828",
}
PHASE_ICON = {
    "NO_COMM": "!", "NOT_READY": "…", "PAUSED": "❚❚",
    "ACTIVE_IDLE": "●", "ACTIVE_MOVING": "➜", "FAULT": "✕",
}


def font(size, bold=False):
    f = QFont()
    f.setPointSizeF(size)
    f.setBold(bold)
    return f


def fit_font(painter, text, size, width, bold=True, min_size=11):
    """Fuente del mayor tamano (<= size) con la que `text` cabe en `width` pixeles."""
    while size > min_size:
        f = font(size, bold)
        painter.setFont(f)
        if painter.fontMetrics().horizontalAdvance(text) <= width:
            return f
        size -= 1
    f = font(min_size, bold)
    painter.setFont(f)
    return f


class Panel(QFrame):
    """Recuadro con titulo."""

    def __init__(self, title, parent=None):
        super().__init__(parent)
        self.setObjectName("panel")
        self.lay = QVBoxLayout(self)
        self.lay.setContentsMargins(18, 14, 18, 16)
        self.lay.setSpacing(10)
        t = QLabel(title.upper())
        t.setObjectName("panelTitle")
        self.lay.addWidget(t)


# ---------------------------------------------------------------- banner de estado
class StatusBanner(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.phase, self.title, self.subtitle = "NOT_READY", "", ""
        self.setMinimumHeight(150)
        self._pulse = 0.0
        t = QTimer(self)
        t.timeout.connect(self._tick)
        t.start(50)

    def _tick(self):
        self._pulse = (self._pulse + 0.05) % 1.0
        if self.phase in ("ACTIVE_MOVING", "FAULT", "NO_COMM"):
            self.update()

    def set_state(self, phase, title, subtitle):
        if (phase, title, subtitle) != (self.phase, self.title, self.subtitle):
            self.phase, self.title, self.subtitle = phase, title, subtitle
            self.update()

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        r = QRectF(self.rect()).adjusted(1, 1, -1, -1)
        c = QColor(PHASE_COLORS[self.phase])
        p.setPen(Qt.NoPen)
        p.setBrush(c)
        p.drawRoundedRect(r, 16, 16)
        # franja animada cuando el robot se mueve o hay alarma
        if self.phase in ("ACTIVE_MOVING", "FAULT", "NO_COMM"):
            import math
            a = 0.10 + 0.10 * (0.5 + 0.5 * math.sin(self._pulse * 2 * math.pi))
            p.setBrush(QColor(255, 255, 255, int(255 * a)))
            p.drawRoundedRect(r, 16, 16)
        # icono
        d = r.height() - 44
        ic = QRectF(r.left() + 26, r.top() + 22, d, d)
        p.setBrush(QColor(255, 255, 255, 40))
        p.drawEllipse(ic)
        p.setPen(QColor("white"))
        p.setFont(font(d * 0.28, True))
        p.drawText(ic, Qt.AlignCenter, PHASE_ICON[self.phase])
        # textos
        tx = ic.right() + 28
        tr = QRectF(tx, r.top() + 14, r.right() - tx - 24, r.height() * 0.42)
        fit_font(p, self.title, 30, tr.width())
        p.drawText(tr, Qt.AlignLeft | Qt.AlignBottom, self.title)
        sr = QRectF(tx, tr.bottom() + 4, r.right() - tx - 24, r.bottom() - tr.bottom() - 14)
        p.setPen(QColor(255, 255, 255, 225))
        p.setFont(font(14))
        p.drawText(sr, Qt.AlignLeft | Qt.AlignTop | Qt.TextWordWrap, self.subtitle)


# ---------------------------------------------------------------- boton de mantener pulsado
class HoldButton(QWidget):
    """Boton que solo actua si se mantiene pulsado `hold_s` segundos (evita activaciones sin querer)."""

    activated = pyqtSignal()

    def __init__(self, text, color, hold_s=1.0, parent=None):
        super().__init__(parent)
        self.text, self.color, self.hold_s = text, QColor(color), hold_s
        self.sub = "Mantener pulsado 1 segundo"
        self.progress = 0.0
        self.enabled_ = True
        self.setMinimumHeight(118)
        self.setCursor(Qt.PointingHandCursor)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)

    def set_enabled(self, on, text=None, sub=None):
        self.enabled_ = on
        if text is not None:
            self.text = text
        if sub is not None:
            self.sub = sub
        self.setCursor(Qt.PointingHandCursor if on else Qt.ForbiddenCursor)
        if not on:
            self._cancel()
        self.update()

    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton and self.enabled_:
            self.progress = 0.0
            self._timer.start(20)

    def mouseReleaseEvent(self, _e):
        self._cancel()

    def leaveEvent(self, _e):
        self._cancel()

    def _cancel(self):
        self._timer.stop()
        self.progress = 0.0
        self.update()

    def _tick(self):
        self.progress += 0.02 / self.hold_s
        if self.progress >= 1.0:
            self._timer.stop()
            self.progress = 0.0
            self.activated.emit()
        self.update()

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        r = QRectF(self.rect()).adjusted(2, 2, -2, -2)
        base = self.color if self.enabled_ else QColor(PANEL_2)
        p.setPen(QPen(QColor(BORDER) if not self.enabled_ else base.lighter(130), 2))
        p.setBrush(base.darker(160) if self.enabled_ else base)
        p.drawRoundedRect(r, 14, 14)
        if self.progress > 0:
            fr = QRectF(r.left(), r.top(), r.width() * self.progress, r.height())
            path = QPainterPath()
            path.addRoundedRect(r, 14, 14)
            p.setClipPath(path)
            p.setPen(Qt.NoPen)
            p.setBrush(base)
            p.drawRect(fr)
            p.setClipping(False)
        p.setPen(QColor(TEXT) if self.enabled_ else QColor(MUTED))
        fit_font(p, self.text, 22, r.width() - 28)
        p.drawText(r.adjusted(0, 14, 0, -r.height() * 0.38), Qt.AlignCenter, self.text)
        p.setFont(font(11.5))
        p.setPen(QColor(255, 255, 255, 200) if self.enabled_ else QColor(MUTED))
        p.drawText(r.adjusted(16, r.height() * 0.58, -16, -8),
                   Qt.AlignHCenter | Qt.AlignTop | Qt.TextWordWrap, self.sub)


class BigButton(QWidget):
    """Boton grande de accion inmediata (Pausar)."""

    clicked = pyqtSignal()

    def __init__(self, text, sub, color, parent=None):
        super().__init__(parent)
        self.text, self.sub, self.color = text, sub, QColor(color)
        self.down = False
        self.setMinimumHeight(118)
        self.setCursor(Qt.PointingHandCursor)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton:
            self.down = True
            self.update()
            self.clicked.emit()     # actua al pulsar, sin esperar a soltar

    def mouseReleaseEvent(self, _e):
        self.down = False
        self.update()

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        r = QRectF(self.rect()).adjusted(2, 2, -2, -2)
        p.setPen(QPen(self.color.lighter(130), 2))
        p.setBrush(self.color.darker(115) if self.down else self.color)
        p.drawRoundedRect(r, 14, 14)
        p.setPen(QColor("#1a1206"))
        fit_font(p, self.text, 22, r.width() - 28)
        p.drawText(r.adjusted(0, 14, 0, -r.height() * 0.38), Qt.AlignCenter, self.text)
        p.setFont(font(11.5, True))
        p.drawText(r.adjusted(16, r.height() * 0.58, -16, -8),
                   Qt.AlignHCenter | Qt.AlignTop | Qt.TextWordWrap, self.sub)


# ---------------------------------------------------------------- comprobaciones
class CheckRow(QWidget):
    def __init__(self, label, parent=None):
        super().__init__(parent)
        self.label, self.detail, self.state = label, "", None   # True/False/None(no critico)
        self.critical = True
        self.setMinimumHeight(44)

    def set(self, ok, detail, critical=True):
        if (ok, detail, critical) != (self.state, self.detail, self.critical):
            self.state, self.detail, self.critical = ok, detail, critical
            self.update()

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        h = self.height()
        col = QColor(OK) if self.state else QColor(ERR if self.critical else WARN)
        c = QRectF(4, h / 2 - 11, 22, 22)
        p.setPen(Qt.NoPen)
        p.setBrush(col)
        p.drawEllipse(c)
        p.setPen(QPen(QColor(BG), 3, cap=Qt.RoundCap, join=Qt.RoundJoin))
        if self.state:
            p.drawPolyline(QPointF(c.left() + 6, c.center().y()),
                           QPointF(c.left() + 10, c.center().y() + 4),
                           QPointF(c.right() - 5, c.top() + 7))
        else:
            p.drawLine(QPointF(c.center().x(), c.top() + 5), QPointF(c.center().x(), c.bottom() - 9))
            p.drawPoint(QPointF(c.center().x(), c.bottom() - 5))
        p.setPen(QColor(TEXT))
        p.setFont(font(13, True))
        p.drawText(QRectF(40, 0, self.width() - 40, h / 2), Qt.AlignLeft | Qt.AlignBottom, self.label)
        p.setPen(QColor(MUTED) if self.state else col)
        p.setFont(font(10.5))
        txt = p.fontMetrics().elidedText(self.detail, Qt.ElideRight, self.width() - 42)
        p.drawText(QRectF(40, h / 2 + 1, self.width() - 40, h / 2),
                   Qt.AlignLeft | Qt.AlignTop, txt)


# ---------------------------------------------------------------- fuerza
class ForceGauge(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.force, self.limit, self.level, self.text = 0.0, 10.0, "none", ""
        self.valid = True
        self.setMinimumHeight(170)

    def set(self, force, limit, level, text, valid):
        self.force, self.limit, self.level, self.text, self.valid = force, limit, level, text, valid
        self.update()

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        col = {"none": QColor(MUTED), "low": QColor(OK), "mid": QColor(WARN),
               "high": QColor(ERR)}[self.level]
        # numero grande
        p.setPen(col if self.valid else QColor(MUTED))
        p.setFont(font(40, True))
        num = f"{self.force:.1f}" if self.valid else "—"
        p.drawText(QRectF(0, 0, w * 0.5, 64), Qt.AlignLeft | Qt.AlignVCenter, num)
        fm = p.fontMetrics()
        nx = fm.horizontalAdvance(num) + 10
        p.setFont(font(18))
        p.setPen(QColor(MUTED))
        p.drawText(QRectF(nx, 0, 80, 64), Qt.AlignLeft | Qt.AlignVCenter, "N")
        p.setPen(col if self.valid else QColor(MUTED))
        fit_font(p, self.text, 14, w - nx - 50, min_size=10)
        p.drawText(QRectF(nx + 40, 0, w - nx - 40, 64), Qt.AlignRight | Qt.AlignVCenter, self.text)
        # barra
        top, bh = 80, 34
        vmax = self.limit * 1.2
        bar = QRectF(0, top, w - 1, bh)
        p.setPen(Qt.NoPen)
        zones = ((0.0, 0.5, OK), (0.5, 0.8, WARN), (0.8, 1.2, ERR))
        for a, b, c in zones:
            zc = QColor(c)
            zc.setAlpha(45)
            p.setBrush(zc)
            p.drawRect(QRectF(bar.left() + bar.width() * a / 1.2, top,
                              bar.width() * (b - a) / 1.2, bh))
        if self.valid:
            frac = min(self.force / vmax, 1.0)
            p.setBrush(col)
            p.drawRoundedRect(QRectF(bar.left(), top + 5, bar.width() * frac, bh - 10), 4, 4)
        # marca del limite
        lx = bar.left() + bar.width() / 1.2
        p.setPen(QPen(QColor(TEXT), 3))
        p.drawLine(QPointF(lx, top - 8), QPointF(lx, top + bh + 8))
        p.setFont(font(11.5, True))
        p.setPen(QColor(TEXT))
        kg = f"{self.limit / 9.81:.1f}".replace(".", ",")
        p.drawText(QRectF(0, top + bh + 10, lx - 6, 24), Qt.AlignRight,
                   f"Parada automática: {self.limit:.0f} N (≈ {kg} kg)")
        p.setPen(QColor(MUTED))
        p.setFont(font(11))
        p.drawText(QRectF(0, top + bh + 10, 60, 24), Qt.AlignLeft, "0 N")


# ---------------------------------------------------------------- pinza
class GripperView(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.state, self.mm = None, None
        self.setMinimumHeight(74)

    def set(self, state, mm):
        if (state, mm) != (self.state, mm if mm is None else round(mm)):
            self.state, self.mm = state, mm
            self.update()

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        h = self.height()
        cx, base_y = 60, 8
        gap = 0 if self.mm is None else min(max(self.mm / 80.0, 0), 1) * 40
        col = QColor(MUTED) if self.state is None else QColor(TEXT)
        p.setPen(Qt.NoPen)
        p.setBrush(col.darker(140))
        p.drawRoundedRect(QRectF(cx - 46, base_y, 92, 18), 4, 4)
        p.setBrush(col)
        p.drawRoundedRect(QRectF(cx - gap / 2 - 12, base_y + 18, 12, h - base_y - 26), 3, 3)
        p.drawRoundedRect(QRectF(cx + gap / 2, base_y + 18, 12, h - base_y - 26), 3, 3)
        p.setPen(QColor(TEXT) if self.state else QColor(MUTED))
        p.setFont(font(22, True))
        txt = (self.state or "sin datos").upper()
        p.drawText(QRectF(130, 6, self.width() - 130, h / 2), Qt.AlignLeft | Qt.AlignBottom, txt)
        p.setPen(QColor(MUTED))
        p.setFont(font(12.5))
        sub = f"Apertura: {self.mm:.0f} mm" if self.mm is not None else "La pinza no envía datos"
        p.drawText(QRectF(130, h / 2 + 4, self.width() - 130, h / 2), Qt.AlignLeft | Qt.AlignTop, sub)


# ---------------------------------------------------------------- mando (lapiz del Omni)
class StylusView(QWidget):
    """Dibuja el lapiz del Omni y resalta el boton delantero cuando esta pulsado."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.clutch, self.moving = None, False
        self.setMinimumHeight(72)

    def set(self, clutch, moving):
        if (clutch, moving) != (self.clutch, self.moving):
            self.clutch, self.moving = clutch, moving
            self.update()

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w = self.width()
        y = 26
        body = QPainterPath()
        body.moveTo(4, y)
        body.lineTo(30, y - 10)
        body.lineTo(162, y - 12)
        body.quadTo(176, y, 162, y + 12)
        body.lineTo(30, y + 10)
        body.closeSubpath()
        p.setPen(QPen(QColor(BORDER), 2))
        p.setBrush(QColor("#3a4757"))
        p.drawPath(body)
        on = bool(self.clutch)
        p.setPen(QPen(QColor(OK).lighter(130) if on else QColor(MUTED), 2))
        p.setBrush(QColor(OK) if on else QColor("#20262e"))
        p.drawRoundedRect(QRectF(44, y - 19, 32, 11), 5, 5)
        p.setPen(QPen(QColor(MUTED), 2))
        p.setBrush(QColor("#d9dee4"))
        p.drawRoundedRect(QRectF(104, y - 19, 32, 11), 5, 5)
        p.setFont(font(9.5))
        p.setPen(QColor(OK) if on else QColor(MUTED))
        p.drawText(QRectF(20, y + 14, 80, 16), Qt.AlignCenter, "delantero")
        p.setPen(QColor(MUTED))
        p.drawText(QRectF(80, y + 14, 80, 16), Qt.AlignCenter, "trasero")
        x0 = 192
        tr = QRectF(x0, 0, w - x0, 32)
        sr = QRectF(x0, 34, w - x0, 38)
        if self.clutch is None:
            col, t, s = QColor(MUTED), "Sin datos del botón", ""
        elif on:
            col = QColor(OK)
            t = "BOTÓN DELANTERO PULSADO"
            s = "El robot sigue su mano" if self.moving else "Control en pausa: el robot no se mueve"
        else:
            col, t, s = QColor(TEXT), "Botón delantero suelto", "El robot se queda quieto"
        p.setPen(col)
        fit_font(p, t, 16, tr.width())
        p.drawText(tr, Qt.AlignLeft | Qt.AlignBottom, t)
        p.setFont(font(11.5))
        p.setPen(QColor(MUTED))
        p.drawText(sr, Qt.AlignLeft | Qt.AlignTop | Qt.TextWordWrap, s)


# ---------------------------------------------------------------- zona de trabajo
class WorkspaceView(QWidget):
    """Vista desde arriba y lateral de la zona de trabajo con la posicion de la herramienta."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.p, self.lo, self.hi = None, (0.2, -0.6, 0.15), (0.8, 0.6, 1.0)
        self.warn = False
        self.setMinimumHeight(190)

    def set(self, p, lo, hi, warn):
        self.p, self.lo, self.hi, self.warn = p, lo, hi, warn
        self.update()

    def _view(self, p, rect, title, ax_h, ax_v, flip_h, lbl):
        # ax_h, ax_v: indices de los ejes en horizontal/vertical de la pantalla
        p.setPen(QColor(MUTED))
        p.setFont(font(11.5, True))
        p.drawText(QRectF(rect.left(), rect.top(), rect.width(), 20), Qt.AlignLeft, title)
        area = rect.adjusted(6, 26, -6, -40)
        lo_h = min(self.lo[ax_h], 0.0)
        hi_h = max(self.hi[ax_h], 0.0)
        lo_v = min(self.lo[ax_v], 0.0)
        hi_v = max(self.hi[ax_v], 0.0)
        span = max(hi_h - lo_h, hi_v - lo_v) * 1.08
        sc = min(area.width(), area.height()) / span
        cx = area.center().x()
        cy = area.center().y()
        mh, mv = (lo_h + hi_h) / 2, (lo_v + hi_v) / 2

        def to(h, v):
            x = (h - mh) * sc
            return QPointF(cx - x if flip_h else cx + x, cy - (v - mv) * sc)

        a = to(self.lo[ax_h], self.lo[ax_v])
        b = to(self.hi[ax_h], self.hi[ax_v])
        box = QRectF(a, b).normalized()
        p.setPen(QPen(QColor(ERR if self.warn else INFO), 2, Qt.DashLine))
        p.setBrush(QColor(91, 155, 240, 22))
        p.drawRect(box)
        # base del robot
        o = to(0.0, 0.0)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(MUTED))
        p.drawRect(QRectF(o.x() - 9, o.y() - 9, 18, 18))
        p.setFont(font(10))
        p.setPen(QColor(MUTED))
        p.drawText(QRectF(o.x() - 60, o.y() + 10, 120, 16), Qt.AlignCenter, "base del robot")
        p.drawText(QRectF(area.left(), area.bottom() + 20, area.width(), 18), Qt.AlignCenter, lbl)
        if self.p is not None:
            q = to(self.p[ax_h], self.p[ax_v])
            p.setPen(QPen(QColor(BG), 3))
            p.setBrush(QColor(WARN if self.warn else OK))
            p.drawEllipse(q, 10, 10)

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        half = (w - 16) / 2
        # vista superior: delante (x) hacia arriba, izquierda (y) a la izquierda
        self._top(p, QRectF(0, 0, half, h))
        self._view(p, QRectF(half + 16, 0, half, h), "VISTA LATERAL", 0, 2, False,
                   "delante →")

    def _top(self, p, rect):
        # en la vista superior: horizontal = y (izquierda +y a la izquierda), vertical = x
        self._view(p, rect, "VISTA DESDE ARRIBA", 1, 0, True, "← izquierda del robot")
