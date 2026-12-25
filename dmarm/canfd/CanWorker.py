"""主端控制线程，计算最新指令并用 CAN 进程确认的反馈发布状态。"""

from collections import deque
from dataclasses import dataclass, replace
from math import degrees
from threading import Condition, Thread
from time import monotonic, perf_counter

from .CanProcess import CanProcessLost
from .DMMotor import MODE_NAMES, Read
from .USBCANFD import JointOverspeed, OperationInterrupted
from .zlgcan import ZlgError

JOINTS = tuple(range(1, 7))
ALL = (*JOINTS, 7)
READ_ORDER = (7, *JOINTS)  # 先探测可拆示教器，再取得新鲜的六轴反馈。
PRIORITY = {"stop": 1, "disable": 2, "disable_all": 3, "close": 4}


@dataclass(frozen=True)
class JointSample:
    """同一轮 J1～J6 的反馈和各自的主机接收时刻，单位 s。"""

    feedback: tuple
    times: tuple

    @property
    def sampled_at(self):
        """六轴反馈收齐的时刻。"""
        return max(self.times)

    @property
    def oldest_at(self):
        """最早的反馈时刻，用于限定整批指令的有效期。"""
        return min(self.times)


@dataclass(frozen=True)
class Snapshot:
    opened: bool
    pendant_connected: bool
    busy: bool
    first_read: bool
    active_nodes: frozenset
    verified: frozenset
    owned: frozenset
    uncertain: frozenset
    streaming: bool
    gravity: bool
    command_until: float
    commands: tuple
    tracking: bool
    coherent: bool
    faulted: bool
    motors: tuple
    message: str
    tx: int
    rx: int
    failed: int
    cycles: int
    hz: float
    joint_feedback_at: float
    tool_feedback_at: float

    @property
    def feedback_at(self):
        if self.motors[6][1] is None:
            return self.joint_feedback_at
        return min(self.joint_feedback_at, self.tool_feedback_at)

    def with_fresh_tool_feedback(self, timeout):
        """超过查询时限时，快照不再提供示教器测量值。"""
        mode, fb = self.motors[6]
        if fb is not None and (7 not in self.active_nodes or perf_counter() - self.tool_feedback_at > timeout):
            return replace(self, motors=(*self.motors[:6], (mode, None)))
        return self


class CanWorker(Thread):
    def __init__(self, bus, listen_only, speed_limit, pose_period, *, queued_cycles, controller, limits_warning):
        super().__init__(name="DMArm-Control")
        self.bus = bus
        self.limits_warning = limits_warning
        self.controller = controller
        self.commands = {}
        self.listen_only = listen_only
        self.tracking = False
        self.pose_period = pose_period
        self.queued_cycles = queued_cycles
        self.speed_limit = speed_limit
        self.cv = Condition()
        self.pending = None
        self.current = "open"
        self.events = deque(maxlen=250)
        self.first_read = False
        self.verified = set()
        self.owned = set()
        self.uncertain = set()
        self.streaming = False
        self.coherent = True
        self.targets = {}
        self.next_monitor = 0.0
        self.message = "正在打开设备"
        self.done = False
        self.faulted = False
        self.publish()

    @property
    def active_nodes(self):
        return ALL if self.bus.tool_present else JOINTS

    @property
    def pendant_connected(self):
        tool = self.bus.motors[7]
        if self.listen_only:
            return tool.feedback is not None and perf_counter() - tool.feedback_at <= self.bus.timeout
        return self.bus.tool_present and (tool.mode is not None or tool.feedback_at > 0)

    @property
    def active_owned(self):
        return self.owned.intersection(self.active_nodes)

    @property
    def active_uncertain(self):
        return self.uncertain.intersection(self.active_nodes)

    def make_snapshot(self, *fields):
        """派生控制线程可在同一次发布中附加业务状态。"""
        return Snapshot(*fields)

    def publish(self):
        with self.cv:
            active = frozenset(self.active_nodes)
            self.state = self.make_snapshot(
                self.bus.started, self.pendant_connected, bool(self.current or self.pending), self.first_read,
                active, active & self.verified, active & self.owned, active & self.uncertain,
                self.streaming, self.controller.gravity_on,
                self.bus.confirmed.expires_at if self.bus.applied else 0.0,
                tuple(self.commands.get(n) for n in JOINTS), self.tracking, self.coherent, self.faulted,
                tuple((m.mode_text, m.feedback) for m in self.bus.motors.values()),
                self.message, self.bus.tx, self.bus.rx, self.bus.failed, self.bus.cycles,
                self.bus.hz if self.streaming else 0.0,
                min(self.bus.motors[n].feedback_at for n in JOINTS), self.bus.motors[7].feedback_at,
            )

    def snapshot(self):
        """返回控制状态并取走上次读取后积累的事件。"""
        with self.cv:
            messages = tuple(self.events)
            self.events.clear()
            state = replace(self.state, busy=bool(self.current or self.pending))
        return state.with_fresh_tool_feedback(self.bus.timeout), messages

    def allow_latest_motion(self, state):
        """扩展状态必须与已发布的指令同批时，派生控制线程可返回 False。"""
        return True

    def latest_state(self):
        """只读最近确认的状态，不取走事件。周期指令已过期时返回 None。"""
        state = self.state
        if not state.streaming or not state.command_until:
            return state.with_fresh_tool_feedback(self.bus.timeout)
        latest = self.bus.latest_motion(state.cycles) if self.allow_latest_motion(state) else None
        if latest is not None:
            command, cycles, hz, tx, rx, failed, tool_present, records = latest
            motors = tuple((MODE_NAMES.get(mode, "—"), fb) for mode, fb, _ in records)
            active = state.active_nodes if tool_present else frozenset(JOINTS)
            if all(state.motors[n - 1][0] == motors[n - 1][0] for n in active):
                commands = list(state.commands)
                for node, mode, (_, data) in command.targets:
                    if node in JOINTS:
                        commands[node - 1] = self.bus.motors[node].joint_command_value(mode, data)
                joint_stamp = min(r[2] for r in records[:6])
                state = replace(state, cycles=cycles, hz=hz, tx=tx, rx=rx, failed=failed, motors=motors,
                                active_nodes=active, pendant_connected=state.pendant_connected and tool_present,
                                owned=state.owned & active, commands=tuple(commands),
                                joint_feedback_at=joint_stamp,
                                tool_feedback_at=records[6][2],
                                command_until=command.expires_at)
        return state.with_fresh_tool_feedback(self.bus.timeout) if perf_counter() < state.command_until else None

    def log(self, message):
        with self.cv:
            self.events.append(message)

    def report(self, message):
        self.message = message
        self.log(message)

    def submit(self, action, nodes=()):
        """投递控制操作。返回值只表示是否入队，执行结果以快照和回读为准。"""
        with self.cv:
            if self.done or (action == "close" and not self.can_close()):
                return False
            priority = PRIORITY.get(action, 0)
            if self.pending and priority <= PRIORITY.get(self.pending[0], 0):
                return False
            if self.current and priority <= PRIORITY.get(self.current, 0):
                return False
            self.pending = (action, tuple(nodes))
            if priority:
                self.bus.interrupt()
            self.cv.notify()
            return True

    def can_close(self):
        """查询可以中断，周期启停、换模和使失能操作须先完成。"""
        with self.cv:
            return (not self.streaming and self.current in (None, "open", "read", "first", "pose_on")
                    and (self.pending is None or self.pending[0] == "read"))

    def checkpoint(self):
        with self.cv:
            if self.pending and PRIORITY.get(self.pending[0], 0) > PRIORITY.get(self.current, 0):
                raise OperationInterrupted()

    def mode(self, node, check=None, *, optional_tool=False):
        return self.bus.read_mode(node, check or self.checkpoint, self.log, optional_tool=optional_tool)

    def status(self, node, check=None, verbose=True, *, optional_tool=False):
        return self.bus.read(node, Read.STATUS, check or self.checkpoint, self.log if verbose else None,
                             optional_tool=optional_tool)

    def special(self, node, code, check=None):
        self.bus.special(node, code, check or self.checkpoint, self.log)

    def require_off(self, node):
        return self.bus.require_off(node, self.checkpoint, self.log)

    def disable(self, nodes):
        """即使某轴失联，也给其余目标逐台发失能。仅状态回读 0 才销账。"""
        self.streaming = False
        self.targets.clear()
        self.commands.clear()
        self.controller.gravity_on = False
        result = self.bus.request("disable", (set(nodes), self.coherent), self.log)
        self.verified.difference_update(result.nodes)
        self.verified.update(result.verified)
        self.owned.difference_update(result.nodes - result.uncertain)
        self.uncertain.difference_update(result.nodes)
        self.uncertain.update(result.uncertain)
        if self.active_uncertain:
            self.report(f"失能未确认 {sorted(self.uncertain)}；请支撑并物理停机")
            return False
        if result.queue_error:
            self.report(f"失能已回读；清发送队列失败：{result.queue_error}")
            self.faulted = True
            return False
        message = f"失能已确认 {sorted(result.nodes - result.uncertain)}"
        if 7 in self.uncertain:
            message += "；末端示教器离线，夹钳失能未确认"
        self.report(message)
        return True

    def clear_motor_command(self, node):
        self.targets[node] = self.bus.motors[node].empty_target()
        self.commands[node] = 0.0

    def enable(self, nodes):
        if self.active_owned or self.active_uncertain or not self.coherent or not set(nodes) <= self.verified:
            raise ZlgError("请先完成目标轴失能确认和模式核对")
        if 7 in nodes:
            fb = self.status(7, optional_tool=True)
            if fb is None:
                nodes = tuple(n for n in nodes if n != 7)
            elif fb.status != 0:
                raise ZlgError(f"ID 7 回读 {fb.status_text}，使能前须确认失能")
        # 先核对全部目标的模式和量程，再给第一台发使能。
        for node in nodes:
            mode = self.bus.motors[node].mode
            if mode not in (1, 2) and not (node == 7 and mode == 4):
                raise ZlgError(f"ID {node} 的当前模式不支持主端控制，请先切换模式")
            self.bus.read_limits(node, self.checkpoint)
        for node in nodes:
            self.special(node, 0xFB)
            self.clear_motor_command(node)
            self.owned.add(node)
            self.verified.discard(node)
            self.special(node, 0xFC)
            fb = self.status(node)
            if fb.status != 1:
                raise ZlgError(f"ID {node} 使能未确认")
            if node in JOINTS and self.bus.motors[node].mode == 2:
                # PV 模式使能后按当前实测位置持位。
                self.set_positions({node: fb.position})
        self.report(f"使能已回读 {sorted(self.active_owned)}")

    def switch_mode(self, value, nodes=JOINTS):
        if self.active_owned or self.active_uncertain or not set(nodes) <= self.verified:
            raise ZlgError("切换模式前请先确认所选节点均已失能")
        for node in nodes:
            self.require_off(node)
        self.write_modes(value, nodes)
        self.report(f"节点 {list(nodes)} 已回读 {self.bus.motors[nodes[0]].mode_text}")

    def write_modes(self, value, nodes):
        # 寄存器写入与回读是额外批次；分频发送的夹钳只在到期的控制轮中加入。
        continuing = {n: target for n, target in self.targets.items()
                      if self.streaming and n in JOINTS and n not in nodes}
        self.coherent = False
        self.bus.request("modes", (value, tuple(nodes), continuing), self.log)
        self.coherent = True

    def start_cycles(self):
        owned = self.active_owned
        if not owned or self.active_uncertain or not self.coherent:
            raise ZlgError("周期发送需要已确认使能的目标轴")
        if 7 not in owned:
            self.targets.pop(7, None)
        for node in READ_ORDER:
            if node not in owned:
                continue
            fb = self.status(node, optional_tool=node == 7)
            if fb is None:
                self.targets.pop(node, None)
                continue
            if fb.status != 1:
                raise ZlgError(f"ID {node} 状态为 {fb.status_text}")
            if node not in self.targets:
                motor = self.bus.motors[node]
                if motor.mode == 2:
                    self.set_positions({node: fb.position})
                else:
                    self.clear_motor_command(node)
        self.bus.request("start", (self.queued_cycles, tuple(self.targets)))
        self.joint_feedback = {n: Read.STATUS for n in JOINTS if n in self.targets}
        self.streaming = True
        mode = "队列发送" if self.queued_cycles else "直接批发"
        self.report(f"周期发送 {sorted(self.targets)} · {mode}")

    def confirm_cycle(self, expected):
        self.check_enabled_feedback(expected)
        for node, mode, (_, data) in self.bus.confirmed.targets:
            if node in self.joint_feedback:
                self.commands[node] = self.bus.motors[node].joint_command_value(mode, data)

    def update_mit_targets(self):
        """只更新已托管的 MIT 轴，PV 轴保持锁存的电机位置。"""
        if not self.controller.gravity_on:
            return
        motors = self.bus.motors
        mit_nodes = [n for n in self.joint_feedback if motors[n].mode == 1]
        if not mit_nodes:
            return
        feedback = tuple(motors[n].feedback for n in JOINTS)
        gravity = self.controller.gravity_commands(feedback)
        for node in mit_nodes:
            motor = motors[node]
            torque = max(-motor.output_limit, min(motor.output_limit, gravity[node - 1]))
            self.targets[node] = motor.command_id, motor.encode_mit(0, 0, torque, 0, 0)

    def current_joint_sample(self):
        """在控制线程确认六轴反馈后读取同一轮样本，不触发收发或刷新。"""
        motors = self.bus.motors
        return JointSample(tuple(motors[n].feedback for n in JOINTS),
                           tuple(motors[n].feedback_at for n in JOINTS))

    def refresh_cycle_feedback(self):
        """接收最近已确认的整轮反馈，返回指令依据的最早采样时刻。"""
        if self.bus.refresh_latest():
            self.confirm_cycle(self.joint_feedback)
        return min(self.bus.motors[n].feedback_at for n in (self.joint_feedback or self.targets))

    def send_targets(self, sampled_at, *, expires_at=None, guard_mit_speed=False, wait_applied=False):
        """提交当前目标。人工操作和要求等待的批次均在实际收发确认后返回。"""
        self.checkpoint()
        has_tool = self.bus.cycle(self.targets, sampled_at, wait_applied=bool(self.current) or wait_applied,
                                  expires_at=expires_at, guard_mit_speed=guard_mit_speed)
        self.confirm_cycle(self.targets if has_tool else self.joint_feedback)

    def cycle(self):
        sampled_at = self.refresh_cycle_feedback()
        self.update_mit_targets()
        self.send_targets(sampled_at)

    def check_enabled_feedback(self, nodes):
        for node in nodes:
            fb = self.bus.motors[node].feedback
            if fb.status != 1:
                raise ZlgError(f"ID {node} 反馈退出使能：{fb.status_text}")

    def stop(self, *, confirm_last=False):
        has_mit = any(self.bus.motors[n].mode == 1 for n in JOINTS)
        if self.streaming and (confirm_last or has_mit or not self.bus.applied):
            # 停发前确认末批 MIT 输出或换模后的首批持位目标。
            self.cycle()
        self.bus.request("stop")
        self.streaming = False
        self.report("周期发送已停止，发送队列已清空")

    def change_running_mode(self, nodes, value):
        """在使能状态下交接，PV 锁存原始电机角，MIT 首帧沿用当前重力补偿。"""
        if not nodes:
            return
        if self.streaming:
            self.cycle()
        else:
            for n in nodes:
                self.status(n)
            self.check_enabled_feedback(nodes)
        feedback = {n: self.bus.motors[n].feedback for n in nodes}
        self.write_modes(value, nodes)
        for n, fb in feedback.items():
            motor = self.bus.motors[n]
            if value == 2:
                self.targets[n] = motor.command_id, motor.encode_pv(fb.position, self.speed_limit)
                self.commands[n] = fb.position
            else:
                self.clear_motor_command(n)
        if not self.streaming:
            return
        # 新模式的首个控制周期按最新反馈填入已开启的 MIT 重力矩。
        self.cycle()
        angle_change, node = max((abs(self.bus.motors[n].feedback.position - fb.position), n)
                                 for n, fb in feedback.items())
        self.log(f"换模前末帧至新模式首帧，最大原始角差 J{node} {degrees(angle_change):.3f}°")

    def local_control(self, action, args):
        ctl = self.controller
        motors = self.bus.motors
        if self.active_uncertain or self.faulted or not self.coherent:
            raise ZlgError("当前通道状态禁止本地控制")
        if action in ("lock", "unlock"):
            node, = args
            previous = 1 if action == "lock" else 2
            if node not in JOINTS or node not in self.owned or motors[node].mode != previous:
                raise ZlgError("当前关节状态不允许此锁定操作")
            self.change_running_mode((node,), 2 if action == "lock" else 1)
            self.report(f"J{node} 锁定目标已设为实测位置" if action == "lock" else f"J{node} 已释放到 MIT")
            return
        if not self.streaming or not set(JOINTS) <= self.owned:
            raise ZlgError("需要六关节均已使能并周期反馈")
        if action in ("gravity_on", "gravity_off"):
            ctl.gravity_on = action == "gravity_on"
            if not ctl.gravity_on:
                for n in JOINTS:
                    if motors[n].mode == 1:
                        self.clear_motor_command(n)
                self.cycle()
            self.report("MIT 重力补偿已开启" if ctl.gravity_on else "MIT 重力补偿已关闭")
            return
        positions = ctl.motor_home(motors)
        ctl.gravity_on = True
        switching = tuple(n for n in JOINTS if motors[n].mode != 2)
        if switching:
            self.write_modes(2, switching)
        self.set_positions(positions)
        self.report(f"已设置六轴 PV 预设目标，限速 {self.speed_limit:g} rad/s")

    def set_positions(self, positions):
        for n, pos in positions.items():
            motor = self.bus.motors[n]
            self.targets[n] = motor.command_id, motor.encode_pv(pos, self.speed_limit)
            self.commands[n] = pos

    def set_zero(self, node):
        if (self.streaming or self.tracking or self.faulted or self.active_uncertain or not self.coherent
                or node not in JOINTS or node not in (self.owned | self.verified)):
            self.report("请停止周期收发，并选择已读取状态的关节设零")
            return
        motor = self.bus.motors[node]
        target = motor.empty_target()
        # 先替换旧坐标目标，设零之后再向电机发送空指令。
        if node in self.owned:
            self.targets[node] = target
            self.commands[node] = 0.0
        self.special(node, 0xFE)
        self.bus.exchange([target], {node: Read.STATUS}, self.checkpoint, self.log)
        fb = motor.feedback
        if fb.status != int(node in self.owned):
            raise ZlgError(f"J{node} 设零后回读 {fb.status_text}")
        self.report(f"J{node} 设零已应答，回读位置 {fb.position:.4f} rad，{fb.status_text}")

    def dispatch(self, action, nodes):
        if action in (*PRIORITY, "pose_off"):
            self.tracking = False
        if action == "close":
            try:
                self.bus.close()
            except (ZlgError, OSError) as error:
                self.faulted = True
                self.report(f"关闭设备失败：{error}")
                self.done = self.bus.process is None
                return
            self.targets.clear()
            self.commands.clear()
            self.controller.gravity_on = False
            self.done = True
            self.report("CAN FD 设备已释放")
            return
        if self.listen_only or not self.bus.started:
            raise ZlgError("控制操作需要已启动且可发送的通道")
        if action in ("disable", "disable_all"):
            if action == "disable_all":
                # 已使能后才移走的示教器仍须尝试失能，回读失败单独保留。
                nodes = set(self.active_nodes) | (self.owned - self.uncertain)
            self.disable(set(nodes))
            return
        if action == "stop":
            self.stop()
            return
        if action in ("lock", "unlock", "gravity_on", "gravity_off", "home"):
            self.local_control(action, nodes)
            return
        if action in ("mit", "pv") and self.active_owned:
            if self.faulted or self.active_uncertain or not self.coherent or not set(JOINTS) <= self.owned:
                raise ZlgError("当前状态禁止整臂换模")
            value = 1 if action == "mit" else 2
            self.change_running_mode(tuple(n for n in JOINTS if self.bus.motors[n].mode != value), value)
            self.report(f"六轴已切换到 {self.bus.motors[1].mode_text}")
            return
        if action == "zero":
            node, = nodes
            self.set_zero(node)
            return
        if self.active_owned and action != "start":
            raise ZlgError("操作前请先失能")
        if self.faulted or self.active_uncertain or self.streaming:
            raise ZlgError("当前通道状态禁止此操作")
        if action == "pose_off":
            self.report("连续姿态读取已停止")
            return
        if self.tracking:
            raise ZlgError("请先结束连续姿态读取")
        if action == "pose_on":
            if not self.first_read:
                raise ZlgError("请先读取 J1 模式")
            self.sample_pose()
            self.tracking = True
            self.report(f"正在连续读取节点 {list(self.active_nodes)} 的失能姿态")
        elif action == "first":
            self.first_read = False
            self.mode(1)
            self.first_read = True
            self.report("J1 模式已回读")
        elif action == "read":
            self.verified.clear()
            self.first_read = False
            missing = []
            differences = []
            enabled = set()
            for node in READ_ORDER:
                try:
                    if self.mode(node, optional_tool=node == 7) is None:
                        self.log("末端示教器未连接，本次只控制六轴")
                        continue
                    if node == 1:
                        self.first_read = True
                    self.bus.read_limits(node, self.checkpoint)
                    differences.extend(self.bus.motors[node].limit_mismatches())
                    status = self.status(node).status
                    if status == 0:
                        self.verified.add(node)
                        self.owned.discard(node)
                        self.uncertain.discard(node)
                    elif status == 1:
                        enabled.add(node)
                except (ZlgError, OSError) as error:
                    missing.append(str(node))
                    self.log(str(error))
            if differences:
                message = "以下量程与设备回读不一致，本次编解码使用设备回读值。\n" + "\n".join(differences)
                self.log(message)
                self.limits_warning(message)
            name = "六轴和夹钳" if 7 in self.active_nodes else "六轴"
            if enabled == set(self.active_nodes) and not self.active_uncertain:
                unsupported = [n for n in self.active_nodes if self.bus.motors[n].mode not in (1, 2)
                               and not (n == 7 and self.bus.motors[n].mode == 4)]
                if unsupported:
                    self.report(f"节点 {unsupported} 的当前模式不支持周期发送")
                else:
                    self.bus.request("adopt", (enabled,))
                    self.owned.update(enabled)
                    self.report(f"{name}均已使能，可直接开始发送")
            else:
                self.report(f"{name}已读取" if not missing else f"待读取节点：{', '.join(missing)}")
        elif action == "enable":
            self.enable(nodes or self.active_nodes)
        elif action in ("mit", "pv"):
            self.switch_mode(1 if action == "mit" else 2)
        elif action in ("tool_mit", "tool_pvt"):
            self.switch_mode(1 if action == "tool_mit" else 4, (7,))
        elif action == "start":
            self.start_cycles()
        elif action == "clear":
            cleared = []
            for node in nodes or self.active_nodes:
                if self.mode(node, optional_tool=node == 7) is None:
                    continue
                if self.status(node).status == 1:
                    raise ZlgError(f"ID {node} 清错前须失能")
                self.special(node, 0xFB)
                fb = self.require_off(node)
                self.log(f"ID {node} 清错后回读 {fb.status_text}，位置 {fb.position:.4f} rad")
                cleared.append(node)
            self.report(f"清错已应答 {cleared}")

    def sample_pose(self):
        self.bus.request("pose", (self.active_nodes,))
        for node in self.active_nodes:
            fb = self.bus.motors[node].feedback
            if node == 7 and fb is None:
                continue
            if fb.status != 0:
                raise ZlgError(f"ID {node} 回读 {fb.status_text}，结束姿态读取")
        self.next_monitor = monotonic() + self.pose_period

    def connection_lost(self, error):
        self.uncertain.update(self.owned)
        self.streaming = self.tracking = False
        self.faulted = True
        self.report(str(error))

    def run(self):
        try:
            self.report(self.bus.open(self.listen_only))
            with self.cv:
                self.current = None
                if not self.listen_only and not self.pending:
                    self.pending = ("read", ())
                self.publish()
            self.loop()
        except CanProcessLost as error:
            self.connection_lost(error)
        except (ZlgError, OSError, AttributeError) as error:
            self.report(f"设备错误：{error}")
        finally:
            try:
                if self.bus.process is not None and self.owned and not self.done:
                    self.disable(self.owned.copy())
            except CanProcessLost as error:
                self.connection_lost(error)
            finally:
                if self.bus.process is not None:
                    try:
                        self.bus.close()
                    except CanProcessLost as error:
                        self.connection_lost(error)
                    except (ZlgError, OSError) as error:
                        self.report(str(error))
            self.done = True
            self.current = None
            self.publish()

    def loop(self):
        while not self.done:
            with self.cv:
                command = self.pending
                self.pending = None
                self.current = command[0] if command else None
                self.bus.generation = self.bus.epoch.value
            try:
                if command:
                    self.dispatch(*command)
                elif self.tracking and monotonic() >= self.next_monitor:
                    self.sample_pose()
                elif self.streaming:
                    self.cycle()
                elif not self.faulted:
                    self.bus.request("receive", log=self.log)
            except OperationInterrupted:
                self.log("普通操作已中断，处理停止请求")
                # 部分使能或换模未核对时先逐轴失能；模式已知时由待处理的停止操作接管。
                if self.owned and (self.current == "enable" or not self.coherent):
                    self.disable(self.owned.copy())
                    with self.cv:
                        if self.pending and self.pending[0] == "stop":
                            # 已清队列并逐轴执行失能，保留回读结果供操作员确认。
                            self.pending = None
            except (ZlgError, OSError, ValueError, OverflowError) as error:
                self.tracking = False
                message = str(error)
                self.log(message)
                if self.owned:
                    self.disable(self.owned.copy() | self.uncertain)
                    self.report(f"{message}；{self.message}")
                else:
                    self.report(message)
                if not command and not self.streaming and not isinstance(error, JointOverspeed):
                    self.faulted = True
            with self.cv:
                self.current = None
                self.publish()
                if not self.streaming and not self.pending and not self.done:
                    self.cv.wait(0.005)
