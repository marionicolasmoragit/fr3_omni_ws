"""Interfaz del operador para la teleoperacion del FR3 con el Omni.

  ros2 run fr3_operator_ui operator_ui                 # con el sistema real (dominio ROS 10)
  ros2 run fr3_operator_ui operator_ui --demo          # ensayo sin robot
  ... --fullscreen                                     # pantalla completa

Barra espaciadora o Esc: PAUSAR el robot (desarma el gate), tambien con ventanas abiertas.
"""
import os
import signal
import sys
import time
from datetime import datetime

from PyQt5.QtCore import QEvent, Qt, QTimer
from PyQt5.QtGui import QColor, QFont
from PyQt5.QtWidgets import (QApplication, QDialog, QGridLayout, QHBoxLayout,
                             QLabel, QListWidget, QListWidgetItem, QMessageBox,
                             QPushButton, QVBoxLayout, QWidget)

from fr3_operator_ui import widgets as W
from fr3_operator_ui.model import (EventTracker, build_view, fmt_duration,
                                    translate_arm_reply)

LEVEL_COLOR = {"info": W.MUTED, "ok": W.OK, "warn": W.WARN, "error": W.ERR}

STYLE = f"""
QWidget {{ background: {W.BG}; color: {W.TEXT}; }}
QFrame#panel {{ background: {W.PANEL}; border: 1px solid {W.BORDER}; border-radius: 14px; }}
QFrame#panel QLabel, QFrame#panel QWidget {{ background: transparent; }}
QLabel#panelTitle {{ color: {W.MUTED}; font-weight: bold; letter-spacing: 1px; }}
QLabel#muted {{ color: {W.MUTED}; }}
QListWidget {{ background: transparent; border: none; }}
QListWidget::item {{ padding: 5px 2px; border-bottom: 1px solid {W.BORDER}; }}
QPushButton {{ background: {W.PANEL_2}; border: 1px solid {W.BORDER}; border-radius: 10px;
               padding: 10px 18px; }}
QPushButton:hover {{ border-color: {W.INFO}; }}
QPushButton:disabled {{ color: {W.MUTED}; }}
QMessageBox, QDialog {{ background: {W.PANEL}; }}
"""

HELP_TEXT = """
<h2>Cómo se usa</h2>
<ol style="line-height:150%">
<li><b>Preparación:</b> todos los puntos de la columna izquierda deben estar en
<span style="color:#2fbf71">verde</span>. Si alguno está en rojo, avise al técnico.</li>
<li><b>Empezar:</b> suelte los botones del mando y <b>mantenga pulsado «Activar control»</b>
durante 1 segundo.</li>
<li><b>Mover el robot:</b> mantenga pulsado el <b>botón delantero</b> del lápiz y mueva la mano.
El robot copia el movimiento. Al soltar el botón, el robot se queda quieto y puede recolocar
la mano con tranquilidad.</li>
<li><b>Pinza:</b> pulse y suelte el <b>botón trasero</b> para abrirla o cerrarla
(solo con el control activo).</li>
<li><b>Precisión:</b> pulse <b>los dos botones a la vez</b> para cambiar entre
<i>precisión alta</i> (movimientos pequeños) y <i>movimiento amplio</i>. Después suelte
los dos y vuelva a pulsar el delantero.</li>
<li><b>Contacto:</b> cuando el robot toque algo notará una ligera resistencia en el lápiz y la
barra de fuerza subirá. Si se supera el límite, el robot se detiene solo.</li>
<li><b>Terminar o ante cualquier duda:</b> «Pausar robot» o la <b>barra espaciadora</b>.</li>
</ol>
<p style="color:#ef5350"><b>Ante cualquier peligro para el paciente, pulse la SETA ROJA de
emergencia.</b> «Pausar» detiene el robot por programa; la seta corta la potencia.</p>
<h3>Colores del recuadro de estado</h3>
<p><span style="color:#2563c9">■</span> Azul: robot en pausa &nbsp;
<span style="color:#0f8f86">■</span> Turquesa: control activo, robot quieto &nbsp;
<span style="color:#1f9d55">■</span> Verde: el robot sigue su mano<br>
<span style="color:#c62828">■</span> Rojo: parada de seguridad &nbsp;
<span style="color:#c2410c">■</span> Naranja: sin conexión &nbsp;
<span style="color:#475569">■</span> Gris: sistema no preparado</p>
"""


class MainWindow(QWidget):
    def __init__(self, backend, log_dir):
        super().__init__()
        self.b = backend
        self.events = EventTracker()
        self.t_session = None
        self.view = None
        self.view_prev_phase = None
        self.msg_t = 0.0
        self.log_file = None
        if log_dir:
            try:
                os.makedirs(log_dir, exist_ok=True)
                name = datetime.now().strftime("sesion_%Y%m%d_%H%M%S.log")
                self.log_file = open(os.path.join(log_dir, name), "a", buffering=1)
            except OSError:
                self.log_file = None
        self.setWindowTitle("Teleoperación FR3 · Puesto del operador")
        self.setMinimumSize(1280, 800)
        self.dialogs = {}               # ventanas abiertas (ninguna bloquea la principal)
        self._build()
        # Filtro de toda la aplicacion: espacio y Esc pausan sea cual sea la ventana activa
        QApplication.instance().installEventFilter(self)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)
        self.refresh()
        if getattr(self.b, "demo", False):
            self.log("info", "DEMO: teclas C botón delantero · G pinza · M precisión · "
                             "F (mantener) fuerza · K cortar conexión.")

    # ------------------------------------------------------------------ construccion
    def _build(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(22, 16, 22, 14)
        root.setSpacing(14)

        # cabecera
        head = QHBoxLayout()
        t = QLabel("Teleoperación FR3")
        t.setFont(W.font(20, True))
        sub = QLabel("Puesto del operador")
        sub.setObjectName("muted")
        sub.setFont(W.font(14))
        head.addWidget(t)
        head.addSpacing(12)
        head.addWidget(sub)
        if getattr(self.b, "demo", False):
            demo = QLabel(" DEMO ")
            demo.setToolTip("Teclas: C botón delantero · G pinza · M precisión · "
                            "F (mantener) fuerza · K cortar conexión")
            demo.setStyleSheet(f"background:{W.WARN}; color:#1a1206; border-radius:6px; "
                               "font-weight:bold; padding:4px;")
            head.addSpacing(16)
            head.addWidget(demo)
        head.addStretch(1)
        self.lbl_session = QLabel("")
        self.lbl_session.setFont(W.font(14))
        self.lbl_session.setObjectName("muted")
        self.lbl_clock = QLabel("")
        self.lbl_clock.setFont(W.font(20, True))
        btn_help = QPushButton("Ayuda")
        btn_help.setFont(W.font(13, True))
        btn_help.clicked.connect(self.show_help)
        head.addWidget(self.lbl_session)
        head.addSpacing(18)
        head.addWidget(self.lbl_clock)
        head.addSpacing(18)
        head.addWidget(btn_help)
        root.addLayout(head)

        self.banner = W.StatusBanner()
        self.banner.setMinimumHeight(140)
        root.addWidget(self.banner)

        grid = QGridLayout()
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(14)
        root.addLayout(grid, 1)

        # --- columna izquierda: preparacion + historial
        prep = W.Panel("Preparación del sistema")
        self.check_rows = {}
        for key, label in (("omni", "Mando háptico"), ("teleop", "Programa del mando"),
                           ("comm", "Conexión con el robot"), ("pose", "Posición del robot"),
                           ("controller", "Control del brazo"), ("force", "Sensor de fuerza"),
                           ("gripper", "Pinza")):
            row = W.CheckRow(label)
            self.check_rows[key] = row
            prep.lay.addWidget(row)
        prep.lay.setSpacing(4)
        self.btn_cal = QPushButton("Poner a cero el sensor de fuerza")
        self.btn_cal.setFont(W.font(12.5))
        self.btn_cal.clicked.connect(self.calibrate)
        prep.lay.addSpacing(4)
        prep.lay.addWidget(self.btn_cal)
        grid.addWidget(prep, 0, 0)

        hist = W.Panel("Historial")
        self.log_list = QListWidget()
        self.log_list.setFont(W.font(12.5))
        self.log_list.setWordWrap(True)
        self.log_list.setFocusPolicy(Qt.NoFocus)
        self.log_list.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        hist.lay.addWidget(self.log_list)
        grid.addWidget(hist, 1, 0)

        # --- columna central: control + fuerza
        ctrl = W.Panel("Control")
        self.btn_activate = W.HoldButton("ACTIVAR CONTROL", "#1f9d55")
        self.btn_activate.activated.connect(self.activate)
        self.btn_pause = W.BigButton("PAUSAR ROBOT", "Detiene el robot al instante · barra espaciadora",
                                     "#f0a92e")
        self.btn_pause.clicked.connect(self.pause)
        bl = QHBoxLayout()
        bl.setSpacing(14)
        bl.addWidget(self.btn_activate, 1)
        bl.addWidget(self.btn_pause, 1)
        ctrl.lay.addLayout(bl)
        self.lbl_msg = QLabel("")
        self.lbl_msg.setFont(W.font(14, True))
        self.lbl_msg.setWordWrap(True)
        self.lbl_msg.setMinimumHeight(30)
        ctrl.lay.addWidget(self.lbl_msg)
        self.lbl_steps = QLabel("")
        self.lbl_steps.setTextFormat(Qt.RichText)
        self.lbl_steps.setWordWrap(True)
        self.lbl_steps.setFont(W.font(13))
        ctrl.lay.addWidget(self.lbl_steps)
        ctrl.lay.addStretch(1)
        grid.addWidget(ctrl, 0, 1)

        force = W.Panel("Fuerza de contacto del robot")
        self.gauge = W.ForceGauge()
        force.lay.addWidget(self.gauge)
        self.lbl_warn = QLabel("")
        self.lbl_warn.setWordWrap(True)
        self.lbl_warn.setFont(W.font(13.5, True))
        self.lbl_warn.setStyleSheet(f"color:{W.WARN};")
        force.lay.addWidget(self.lbl_warn)
        force.lay.addStretch(1)
        grid.addWidget(force, 1, 1)

        # --- columna derecha: mando, pinza, zona
        right = QVBoxLayout()
        right.setSpacing(14)
        mando = W.Panel("Mando háptico")
        self.stylus = W.StylusView()
        mando.lay.addWidget(self.stylus)
        self.lbl_mode = QLabel("")
        self.lbl_mode.setFont(W.font(15, True))
        self.lbl_mode_sub = QLabel("")
        self.lbl_mode_sub.setObjectName("muted")
        self.lbl_mode_sub.setWordWrap(True)
        self.lbl_mode_sub.setFont(W.font(12))
        mando.lay.addWidget(self.lbl_mode)
        mando.lay.addWidget(self.lbl_mode_sub)
        right.addWidget(mando)

        grip = W.Panel("Pinza")
        self.grip = W.GripperView()
        grip.lay.addWidget(self.grip)
        g2 = QLabel("Botón trasero del mando: abrir / cerrar (con el control activo)")
        g2.setObjectName("muted")
        g2.setFont(W.font(12))
        grip.lay.addWidget(g2)
        right.addWidget(grip)

        ws = W.Panel("Zona de trabajo permitida")
        self.ws = W.WorkspaceView()
        ws.lay.addWidget(self.ws, 1)
        self.lbl_edge = QLabel("")
        self.lbl_edge.setWordWrap(True)
        self.lbl_edge.setFont(W.font(12.5, True))
        self.lbl_edge.setStyleSheet(f"color:{W.WARN};")
        ws.lay.addWidget(self.lbl_edge)
        right.addWidget(ws, 1)
        rw = QWidget()
        rw.setLayout(right)
        right.setContentsMargins(0, 0, 0, 0)
        grid.addWidget(rw, 0, 2, 2, 1)

        grid.setColumnStretch(0, 26)
        grid.setColumnStretch(1, 40)
        grid.setColumnStretch(2, 34)
        grid.setRowStretch(0, 0)
        grid.setRowStretch(1, 1)

        # pie: recordatorio de la seta
        foot = QLabel("⚠  Ante cualquier peligro para el paciente pulse la SETA ROJA de emergencia. "
                      "«Pausar robot» detiene el robot por programa; la seta corta la potencia.")
        foot.setFont(W.font(12.5, True))
        foot.setWordWrap(True)
        foot.setAlignment(Qt.AlignCenter)
        foot.setStyleSheet(f"background:#3a1416; color:#ffb4b0; border:1px solid {W.ERR}; "
                           "border-radius:10px; padding:10px;")
        root.addWidget(foot)

    # ------------------------------------------------------------------ acciones
    def activate(self):
        v = self.view
        if v is None or not v.can_activate:
            return
        self.set_msg("Activando…", W.MUTED)
        self.b.request_enable(True)

    def pause(self):
        self.set_msg("Pausando…", W.MUTED)
        self.b.request_enable(False)

    def calibrate(self):
        box = QMessageBox(self)
        box.setWindowTitle("Poner a cero el sensor de fuerza")
        box.setIcon(QMessageBox.Question)
        box.setText("<b>Antes de continuar:</b><br>el robot y la pinza no deben tocar nada "
                    "ni a nadie, y nadie debe tocar el robot.<br><br>¿Poner a cero ahora?")
        box.setFont(W.font(13))
        box.setStandardButtons(QMessageBox.Yes | QMessageBox.Cancel)
        box.button(QMessageBox.Yes).setText("Sí, poner a cero")
        box.button(QMessageBox.Cancel).setText("Cancelar")
        box.button(QMessageBox.Yes).clicked.connect(self.confirm_calibrate)
        self.open_dialog("calibrate", box)

    def confirm_calibrate(self):
        # La ventana no bloquea: mientras estaba abierta se ha podido activar el control
        if self.view is None or not self.view.can_calibrate:
            self.set_msg("Ahora no se puede poner a cero: pause el robot.", W.WARN)
            return
        self.b.request_zero_bias()
        self.set_msg("Poniendo a cero el sensor de fuerza (1 s)…", W.MUTED)

    def open_dialog(self, name, dialog):
        """Muestra una ventana sin bloquear los botones de la principal."""
        old = self.dialogs.pop(name, None)
        if old is not None:
            old.close()
        dialog.setWindowModality(Qt.NonModal)
        self.dialogs[name] = dialog
        dialog.show()
        dialog.raise_()

    def close_dialogs(self):
        for d in list(self.dialogs.values()):
            d.close()
        self.dialogs.clear()

    def eventFilter(self, obj, event):
        if (event.type() == QEvent.KeyPress
                and event.key() in (Qt.Key_Space, Qt.Key_Escape)):
            if not event.isAutoRepeat():
                self.close_dialogs()
                modal = QApplication.activeModalWidget()     # confirmacion de cierre
                if modal is not None:
                    modal.reject()
                self.pause()
            return True         # ningun boton ni ventana se queda con estas teclas
        return super().eventFilter(obj, event)

    def show_help(self):
        d = QDialog(self)
        d.setWindowTitle("Ayuda")
        d.setMinimumWidth(760)
        lay = QVBoxLayout(d)
        lbl = QLabel(HELP_TEXT)
        lbl.setWordWrap(True)
        lbl.setFont(W.font(13))
        lbl.setTextFormat(Qt.RichText)
        lay.addWidget(lbl)
        ok = QPushButton("Entendido")
        ok.setFont(W.font(13, True))
        ok.clicked.connect(d.accept)
        lay.addWidget(ok, alignment=Qt.AlignRight)
        self.open_dialog("help", d)

    STEPS = (
        ("ready", "Todo en verde en «Preparación»"),
        ("activate", "Botones del mando sueltos · mantener «Activar control»"),
        ("move", "Botón delantero pulsado y mover la mano"),
        ("stop", "Al terminar: «Pausar robot»"),
    )

    def steps_html(self, v):
        current = {"NOT_READY": "ready", "NO_COMM": "ready", "PAUSED": "activate",
                   "FAULT": "activate", "ACTIVE_IDLE": "move", "ACTIVE_MOVING": "stop"}[v.phase]
        rows = []
        for i, (key, text) in enumerate(self.STEPS, 1):
            if key == current:
                rows.append(f'<tr><td style="color:{W.TEXT};font-weight:bold;padding:3px 10px 3px 0">'
                            f'➜ {i}</td><td style="color:{W.TEXT};font-weight:bold;padding:3px 0">'
                            f'{text}</td></tr>')
            else:
                rows.append(f'<tr><td style="color:{W.MUTED};padding:3px 10px 3px 0">&nbsp;&nbsp;{i}</td>'
                            f'<td style="color:{W.MUTED};padding:3px 0">{text}</td></tr>')
        return (f'<div style="color:{W.MUTED};font-size:11pt;letter-spacing:1px">PASOS</div>'
                f'<table>{"".join(rows)}</table>')

    def set_msg(self, text, color):
        if text:
            self.msg_t = time.monotonic()
        self.lbl_msg.setText(text)
        self.lbl_msg.setStyleSheet(f"color:{color};")

    def log(self, level, text):
        stamp = datetime.now().strftime("%H:%M:%S")
        it = QListWidgetItem(f"{stamp}   {text}")
        it.setForeground(QColor(LEVEL_COLOR[level]))
        self.log_list.insertItem(0, it)
        while self.log_list.count() > 300:
            self.log_list.takeItem(self.log_list.count() - 1)
        if self.log_file:
            self.log_file.write(f"{datetime.now().isoformat(timespec='seconds')} "
                                f"[{level}] {text}\n")

    # ------------------------------------------------------------------ respuestas
    def handle_reply(self, kind, ok, message):
        if kind == "enable_off":
            if ok:
                self.set_msg("Robot en pausa.", W.INFO)
                self.log("info", "Pausa solicitada por el operador.")
            else:
                why = ("no responde" if message in ("__no_service__", "__timeout__") else message)
                self.set_msg("¡NO SE HA PODIDO PAUSAR! Use la seta de emergencia si hay peligro.", W.ERR)
                self.log("error", f"No se ha podido pausar ({why}).")
                box = QMessageBox(
                    QMessageBox.Critical, "No se ha podido pausar",
                    "<h2>No se ha podido pausar el robot</h2>"
                    "<p>El ordenador del robot no responde.</p>"
                    "<p><b>Si hay cualquier peligro, pulse la SETA ROJA de emergencia.</b></p>",
                    QMessageBox.Ok, self)
                self.open_dialog("pause_error", box)
        elif kind == "enable_on":
            if ok:
                self.set_msg("Control activado.", W.OK)
                self.log("ok", "Control activado por el operador.")
                if self.t_session is None:
                    self.t_session = time.monotonic()
            else:
                text = ("No hay conexión con el robot." if message in ("__no_service__", "__timeout__")
                        else translate_arm_reply(False, message))
                self.set_msg(text, W.ERR)
                self.log("error", f"No se ha podido activar: {text}")
        elif kind == "zero_bias":
            if ok:
                self.set_msg("Sensor de fuerza puesto a cero.", W.OK)
                self.log("ok", "Sensor de fuerza puesto a cero.")
            else:
                self.set_msg("No se ha podido poner a cero el sensor de fuerza.", W.ERR)
                self.log("error", "No se ha podido poner a cero el sensor de fuerza.")

    # ------------------------------------------------------------------ refresco
    def refresh(self):
        now = time.monotonic()
        for r in self.b.poll_replies():
            self.handle_reply(*r)
        s = self.b.snapshot()
        v = build_view(s, now)
        self.view = v
        if (self.view_prev_phase is not None and v.phase != self.view_prev_phase
                and now - self.msg_t > 2.0):
            self.set_msg("", W.MUTED)          # el mensaje anterior ya no aplica
        self.view_prev_phase = v.phase
        for level, text in self.events.update(v):
            self.log(level, text)

        self.banner.set_state(v.phase, v.title, v.subtitle)
        for c in v.checks:
            self.check_rows[c.key].set(c.ok, c.detail, c.critical)
        self.btn_cal.setEnabled(v.can_calibrate)
        self.lbl_steps.setText(self.steps_html(v))

        if v.armed:
            self.btn_activate.set_enabled(False, "CONTROL ACTIVO", "Use «Pausar robot» para detenerlo")
        elif v.can_activate:
            self.btn_activate.set_enabled(True, "ACTIVAR CONTROL", "Mantener pulsado 1 segundo")
        else:
            self.btn_activate.set_enabled(False, "ACTIVAR CONTROL", v.activate_hint or "No disponible")

        self.gauge.set(v.force, s.force_limit, v.force_level, v.force_text,
                       next(c.ok for c in v.checks if c.key == "force"))
        warns = list(v.warnings)
        self.lbl_warn.setText("\n".join("⚠ " + w for w in warns))

        self.stylus.set(v.clutch, v.moving)
        if v.mode == "FINO":
            self.lbl_mode.setText("Precisión: ALTA")
        elif v.mode == "GRUESO":
            self.lbl_mode.setText("Precisión: MOVIMIENTO AMPLIO")
        else:
            self.lbl_mode.setText("Precisión: —")
        self.lbl_mode_sub.setText(v.mode_text + " Cambiar: los dos botones a la vez.")

        self.grip.set(v.gripper, v.gripper_mm)
        self.ws.set(v.position, s.ws_min, s.ws_max, v.edge_warning is not None)
        self.lbl_edge.setText("⚠ " + v.edge_warning if v.edge_warning else "")

        self.lbl_clock.setText(datetime.now().strftime("%H:%M"))
        if self.t_session is not None:
            self.lbl_session.setText(f"Sesión: {fmt_duration(now - self.t_session)}")

    # ------------------------------------------------------------------ teclado (demo)
    def keyPressEvent(self, e):
        if getattr(self.b, "demo", False) and not e.isAutoRepeat():
            k = e.text().upper()
            if k in "CGMFK" and k:
                self.b.key(k, True)
        super().keyPressEvent(e)

    def keyReleaseEvent(self, e):
        if getattr(self.b, "demo", False) and not e.isAutoRepeat() and e.text().upper() == "F":
            self.b.key("F", False)
        super().keyReleaseEvent(e)

    def closeEvent(self, e):
        if self.view is not None and self.view.armed:
            box = QMessageBox(self)
            box.setWindowTitle("Cerrar la interfaz")
            box.setIcon(QMessageBox.Warning)
            box.setText("El control está activo. ¿Pausar el robot y cerrar?")
            box.setStandardButtons(QMessageBox.Yes | QMessageBox.Cancel)
            box.button(QMessageBox.Yes).setText("Pausar y cerrar")
            box.button(QMessageBox.Cancel).setText("Cancelar")
            if box.exec_() != QMessageBox.Yes:
                e.ignore()
                return
            self.b.request_enable(False)
            time.sleep(0.5)
        self.shutdown_window()
        e.accept()

    def shutdown_window(self):
        self.timer.stop()
        self.close_dialogs()
        if self.log_file and not self.log_file.closed:
            self.log_file.close()

    def stop_by_signal(self):
        """Cierre pedido por el sistema (Ctrl+C del lanzador): pausar si hacia falta."""
        if self.view is not None and self.view.armed:
            self.log("warn", "Cierre pedido por el sistema: pausando el robot.")
            self.b.request_enable(False)
            time.sleep(0.5)
        self.shutdown_window()
        QApplication.instance().quit()


def main(argv=None):
    argv = list(sys.argv if argv is None else argv)
    demo = "--demo" in argv
    full = "--fullscreen" in argv
    argv = [a for a in argv if a not in ("--demo", "--fullscreen")]

    app = QApplication(argv)
    f = QFont()
    for fam in ("Ubuntu", "Noto Sans", "DejaVu Sans"):
        f.setFamily(fam)
        if QFont(fam).exactMatch():
            break
    f.setPointSizeF(13)
    app.setFont(f)
    app.setStyleSheet(STYLE)

    if demo:
        from fr3_operator_ui.demo_backend import DemoBackend
        backend = DemoBackend()
    else:
        from fr3_operator_ui.ros_backend import RosBackend
        backend = RosBackend(args=argv)

    log_dir = os.environ.get("FR3_UI_LOG_DIR", os.path.expanduser("~/operador_logs"))
    win = MainWindow(backend, None if demo else log_dir)
    if full:
        win.showFullScreen()
    else:
        win.resize(1600, 960)
        win.show()
    # El temporizador de refresco devuelve el control a Python y deja atender las senales
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: QTimer.singleShot(0, win.stop_by_signal))
    try:
        rc = app.exec_()
    finally:
        backend.shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
