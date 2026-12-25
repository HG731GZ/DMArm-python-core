"""原主端的本机控制、CAN FD 监视、关节状态和实体视图绑定。"""

from math import degrees

from PyQt5 import QtCore, QtGui, QtWidgets

from ..canfd.CanConfig import CANFD_CHANNEL_INDEX, CANFD_DEVICE_INDEX
from ..canfd.CanWorker import ALL, JOINTS
from ..control.Robot_UR import ArmModel, Robot_UR
from .ui_Form1 import Ui_Form1
from .ui_ZeroDialog import Ui_ZeroDialog


class MainWindow(QtWidgets.QMainWindow):
    form_class = Ui_Form1
    limits_warning = QtCore.pyqtSignal(str)

    def __init__(self, create_worker, model_path, refresh_ms, display_ms):
        super().__init__()
        self.create_worker = create_worker
        self.ui = ui = self.form_class()
        ui.setupUi(self)
        self.limits_warning.connect(self.show_limits_warning, QtCore.Qt.QueuedConnection)
        self.arm_model = ArmModel.from_urdf(model_path)
        ui.armView.set_model(model_path, self.arm_model.assembly)
        self.last_feedback = None
        self.display_state = None
        self.worker = None
        self.closing_window = False
        ui.channelLabel.setText(f"设备 {CANFD_DEVICE_INDEX}  /  通道 {CANFD_CHANNEL_INDEX}  ·  1 / 5 Mbit/s")
        for table in (ui.feedbackTable, ui.anglesTable):
            table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
            table.horizontalHeader().setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeToContents)
        self.timer = QtCore.QTimer(self, interval=refresh_ms)
        self.timer.timeout.connect(self.refresh)
        self.display_timer = QtCore.QTimer(self, interval=display_ms)
        self.display_timer.timeout.connect(self.refresh_master_display)
        ui.openButton.clicked.connect(self.toggle_device)
        ui.readAllButton.clicked.connect(lambda: self.command("read"))
        ui.trackPose.clicked.connect(lambda on: self.command("pose_on" if on else "pose_off"))
        ui.enableButton.clicked.connect(lambda: self.command("enable"))
        ui.disableButton.clicked.connect(lambda: self.command("disable_all"))
        ui.clearButton.clicked.connect(lambda: self.command("clear"))
        ui.sendButton.clicked.connect(self.toggle_sending)
        ui.mitButton.clicked.connect(lambda: self.command("mit"))
        ui.pvButton.clicked.connect(lambda: self.command("pv"))
        ui.gravityButton.clicked.connect(self.toggle_gravity)
        ui.homeButton.clicked.connect(lambda: self.command("home"))
        ui.toolMitButton.clicked.connect(lambda: self.command("tool_mit"))
        ui.toolPvtButton.clicked.connect(lambda: self.command("tool_pvt"))
        self.lock_buttons = [getattr(ui, f"lockJ{n}") for n in JOINTS]
        for node, button in zip(JOINTS, self.lock_buttons):
            button.clicked.connect(lambda checked, n=node: self.toggle_lock(n))
        self.zero_dialog = QtWidgets.QDialog(self)
        self.zero_ui = Ui_ZeroDialog()
        self.zero_ui.setupUi(self.zero_dialog)
        ui.zeroButton.clicked.connect(self.open_zero_dialog)
        self.zero_ui.jointBox.currentIndexChanged.connect(
            lambda index: self.zero_ui.applyButton.setEnabled(index >= 0))
        self.zero_ui.cancelButton.clicked.connect(self.zero_dialog.reject)
        self.zero_ui.applyButton.clicked.connect(self.zero_dialog.accept)
        self.zero_dialog.accepted.connect(self.set_selected_zero)
        self.tool_fields = (ui.toolValue0, ui.toolValue1, ui.toolValue2, ui.toolValue3,
                            ui.toolValue4, ui.toolValue5, ui.toolValue6, ui.toolValue7)

    def toggle_device(self):
        if self.worker is None:
            self.open_device()
        else:
            self.close_device()

    def toggle_sending(self):
        self.command("stop" if self.worker.state.streaming else "start")

    def toggle_gravity(self):
        self.command("gravity_off" if self.worker.state.gravity else "gravity_on")

    def toggle_lock(self, node):
        mode, _ = self.worker.state.motors[node - 1]
        self.command("unlock" if mode == "PV" else "lock", (node,))

    def open_zero_dialog(self):
        self.zero_ui.jointBox.setCurrentIndex(-1)
        self.zero_dialog.show()
        self.zero_dialog.raise_()
        self.zero_dialog.activateWindow()

    def set_selected_zero(self):
        index = self.zero_ui.jointBox.currentIndex()
        if index >= 0 and self.ui.zeroButton.isEnabled():
            self.command("zero", (JOINTS[index],))

    def command(self, action, nodes=()):
        if self.worker is not None:
            self.worker.submit(action, nodes)
            self.refresh()

    def open_device(self):
        try:
            self.worker = self.create_worker(
                listen_only=self.ui.listenOnly.isChecked(), limits_warning=self.limits_warning.emit,
            )
        except (OSError, ValueError) as error:
            self.ui.controlStatus.setText(f"参数错误：{error}")
            return
        self.start_worker()

    def start_worker(self):
        self.worker.start()
        self.timer.start()
        self.display_timer.start()
        self.refresh()

    def show_limits_warning(self, message):
        QtWidgets.QMessageBox.warning(self, "电机量程不匹配", message)

    def refresh(self):
        worker = self.worker
        if worker is None:
            return
        state, messages = worker.snapshot()
        previous = self.display_state
        self.display_state = state
        alive = worker.is_alive()
        if messages:
            self.ui.frameLog.appendPlainText("\n".join(messages))
        self.ui.rxCount.setText(f"TX {state.tx}  RX {state.rx}  失败 {state.failed}")
        self.ui.controlStatus.setText(
            f"周期 {state.cycles} 次 · {state.hz:.1f} Hz  |  {state.message}")
        self.statusBar().showMessage(state.message)
        ui = self.ui
        control = alive and state.opened and not worker.listen_only
        ready = control and not state.busy and not state.uncertain and not state.faulted
        idle = ready and not state.owned and not state.streaming
        ui.trackPose.setEnabled(idle and state.first_read)
        ui.trackPose.setChecked(state.tracking)
        idle = idle and not state.tracking
        ui.openButton.setText("关闭设备" if alive else "打开设备")
        ui.openButton.setEnabled(not alive or (state.opened and worker.can_close()))
        ui.listenOnly.setEnabled(not alive)
        ui.readAllButton.setEnabled(idle)
        ui.enableButton.setEnabled(idle and state.coherent and state.verified == state.active_nodes)
        ui.clearButton.setEnabled(idle)
        ui.disableButton.setEnabled(control)
        ui.sendButton.setEnabled((control and state.streaming) or (ready and state.owned == state.active_nodes))
        powered = ready and state.coherent and state.owned == state.active_nodes
        can_zero = ready and state.coherent and state.first_read and not (state.streaming or state.tracking)
        ui.zeroButton.setEnabled(can_zero)
        if self.zero_dialog.isVisible() and not can_zero:
            self.zero_dialog.reject()
        active = ready and state.streaming and state.coherent
        six_active = active and set(JOINTS) <= state.owned
        self.refresh_motion_controls(previous, idle=idle, powered=powered, six_active=six_active)
        for button in (ui.toolMitButton, ui.toolPvtButton):
            button.setEnabled(idle and 7 in state.verified)
        if alive and state.uncertain:
            ui.deviceStatus.setText("失能未确认")
        elif state.faulted:
            ui.deviceStatus.setText("设备通信异常")
        elif state.opened and 7 not in state.active_nodes:
            ui.deviceStatus.setText("已连接 · 末端示教器未连接")
        elif state.opened:
            ui.deviceStatus.setText("已连接 · 只听" if worker.listen_only else "已连接")
        else:
            ui.deviceStatus.setText("正在打开" if alive else "未连接")
        if not alive:
            worker.join()
            self.timer.stop()
            self.display_timer.stop()
            self.worker = None
            self.display_state = None
            self.refresh_master_display()
            if self.closing_window:
                QtCore.QTimer.singleShot(0, self.close)

    def refresh_motion_controls(self, previous, *, idle, powered, six_active):
        """基于本次快照更新运动控件，扩展窗口可对照上一份快照处理状态切换。"""
        self.set_motion_buttons(idle=idle, powered=powered, six_active=six_active, stop_text="停止发送")

    def set_motion_buttons(self, *, idle, powered, six_active, stop_text):
        state, ui = self.display_state, self.ui
        ui.sendButton.setText(stop_text if state.streaming else "开始发送")
        for btn in (ui.mitButton, ui.pvButton):
            btn.setEnabled((idle and set(JOINTS) <= state.verified) or powered)
        ui.gravityButton.setEnabled(six_active)
        ui.gravityButton.setText("关闭重力补偿" if state.gravity else "开启重力补偿")
        ui.homeButton.setEnabled(six_active)
        for node, button, (mode, _) in zip(JOINTS, self.lock_buttons, state.motors):
            button.setEnabled(powered and mode in ("MIT", "PV"))
            button.setText(f"J{node} 释放" if mode == "PV" and node in state.owned else f"J{node} 锁定")

    def refresh_master_display(self):
        state = self.display_state
        available = state is not None and state.opened and not state.faulted
        feedback = state.motors if available else (("—", None),) * len(ALL)
        if not available and feedback == self.last_feedback:
            return
        if feedback != self.last_feedback:
            self.show_feedback(feedback)
            self.last_feedback = feedback
        self.show_commands(state if available else None, feedback)

    def show_commands(self, state, feedback):
        commands = state.commands if state is not None else (None,) * len(JOINTS)
        for node, (mode, _), value in zip(JOINTS, feedback, commands):
            unit = "rad" if mode == "PV" else "N·m"
            self.ui.anglesTable.item(node - 1, 4).setText("—" if value is None else f"{value:.3f} {unit}")

    def show_feedback(self, motors):
        joints = [fb for _, fb in motors[:6]]
        model = self.arm_model.pose(*Robot_UR.joint_state(joints)) if all(joints) else None
        view = self.ui.armView
        view.master = model
        self.ui.masterLegend.setEnabled(model is not None)
        self.ui.assemblyPreviewLabel.setVisible(model is None)
        view.update()
        table = self.ui.anglesTable
        for i in range(6):
            values = ("—", "—", "—") if model is None else (
                f"{degrees(model.Angle[i]):.2f}", f"{model.Velocity[i]:.3f}", f"{model.Tau_G_Motor[i]:.3f}")
            for col, value in enumerate(values, 1):
                table.item(i, col).setText(value)
        hot = QtGui.QBrush(QtGui.QColor("#ffc4c4"))
        for node, (mode_text, fb) in enumerate(motors, 1):
            if fb is None:
                fields = ["—"] * 6
            else:
                fields = [f"{fb.position:.4f}", f"{fb.velocity:.4f}", f"{fb.torque:.4f}",
                          str(fb.mos), str(fb.rotor), fb.status_text]
            if node <= 6:
                for column, value in enumerate([*fields, mode_text], 1):
                    self.ui.feedbackTable.item(node - 1, column).setText(value)
                for column in (4, 5):
                    over = fb is not None and (fb.mos if column == 4 else fb.rotor) > 60
                    self.ui.feedbackTable.item(node - 1, column).setBackground(hot if over else QtGui.QBrush())
            else:
                fields[0] = f"{degrees(fb.position):.2f}" if fb else "—"
                fields.insert(3, f"{fb.grip_force:.2f}" if fb else "—")
                for label, value in zip(self.tool_fields, [*fields, mode_text]):
                    label.setText(value)
                for label, value in zip(self.tool_fields[4:6], (fb.mos, fb.rotor) if fb else (0, 0)):
                    label.setStyleSheet("background-color: #ffc4c4" if value > 60 else "")

    def close_device(self):
        return self.worker.submit("close")

    def closeEvent(self, event):
        if self.worker is not None:
            event.ignore()
            if self.close_device():
                self.closing_window = True
        else:
            super().closeEvent(event)
