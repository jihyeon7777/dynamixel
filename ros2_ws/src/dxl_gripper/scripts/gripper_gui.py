#!/usr/bin/env python3
"""Demo GUI for the DYNAMIXEL gripper.

Buttons / keys: 벌리기 (O), 잡기 (Space), 정지 (S), angle slider.
Shows each finger's angle and current, and whether something is held.
Needs gripper.launch.py running (demo.launch.py starts both).

Grasp verdict (gripper_setup.md 11, Goal Current 400 mA, target -5 deg):
  reached_goal -> nothing between the fingers, stalled -> something is held.
"""
import math
import signal
import sys
import time

from control_msgs.action import GripperCommand
from pal_statistics_msgs.msg import Statistics
from PyQt5 import QtCore, QtGui, QtWidgets
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

ACTION = '/gripper_controller/gripper_cmd'
OPEN_DEG = 50.0         # just inside the URDF upper limit (0.90 rad = 51.6 deg)
GRASP_DEG = -5.0        # inside the object: fingers stall on it and push with Goal Current
SLIDER_MAX_DEG = 50
LOST_DEG = -3.0         # while holding: average angle below this = object slipped out
CURRENT_BAR_MA = 500    # current bar full scale
STALE_S = 1.5           # no state data for this long = not connected
MOTORS = ('dxl1', 'dxl2')

# banner states: (text color, background)
STYLE = {
    'idle': ('#ffffff', '#6b7280'),
    'moving': ('#ffffff', '#2563eb'),
    'held': ('#ffffff', '#16a34a'),
    'empty': ('#1f2937', '#fbbf24'),
    'lost': ('#ffffff', '#dc2626'),
    'blocked': ('#1f2937', '#fbbf24'),
    'offline': ('#ffffff', '#7f1d1d'),
}


class GripperNode(Node):
    """ROS side: action client + per-motor state. The GUI polls it."""

    def __init__(self):
        super().__init__('gripper_gui')
        self.goal_current = self.declare_parameter('goal_current', 400).value
        self.client = ActionClient(self, GripperCommand, ACTION)
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            Statistics, '/controller_manager/introspection_data/full', self.on_stats, qos)
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)
        self.fingers = {}       # motor -> (deg, mA), from ros2_control introspection
        self.joint = None       # (deg, effort): average of both motors, fallback
        self.stamp = 0.0
        self.seq = 0            # id of the latest command; older results are ignored
        self.events = []        # (kind, deg, status, result) for the GUI

    def on_stats(self, msg):
        vals = {}
        for s in msg.statistics:
            for m in MOTORS:
                if s.name == f'state_interface.{m}/Present Position':
                    vals.setdefault(m, {})['pos'] = math.degrees(s.value)
                elif s.name == f'state_interface.{m}/Present Current':
                    vals.setdefault(m, {})['cur'] = s.value
        for m, v in vals.items():
            if 'pos' in v and 'cur' in v:
                self.fingers[m] = (v['pos'], v['cur'])
                self.stamp = time.monotonic()

    def on_joint_states(self, msg):
        if 'gripper_joint' not in msg.name:
            return
        i = msg.name.index('gripper_joint')
        eff = msg.effort[i] if len(msg.effort) > i else float('nan')
        self.joint = (math.degrees(msg.position[i]), eff)
        if not self.fingers:  # mock hardware has no per-motor data
            self.stamp = time.monotonic()

    def connected(self):
        return self.client.server_is_ready() and time.monotonic() - self.stamp < STALE_S

    def average(self):
        """(deg, mA) averaged over both fingers."""
        if self.fingers:
            vals = list(self.fingers.values())
            return (sum(v[0] for v in vals) / len(vals), sum(v[1] for v in vals) / len(vals))
        return self.joint if self.joint else (float('nan'), float('nan'))

    def send(self, deg, kind):
        self.seq += 1
        seq = self.seq
        goal = GripperCommand.Goal()
        goal.command.position = math.radians(deg)
        future = self.client.send_goal_async(goal)
        future.add_done_callback(lambda f: self._accepted(f, seq, kind, deg))

    def _accepted(self, future, seq, kind, deg):
        handle = future.result()
        if seq != self.seq:
            return
        if not handle.accepted:
            self.events.append((kind, deg, None, None))
            return
        handle.get_result_async().add_done_callback(lambda f: self._done(f, seq, kind, deg))

    def _done(self, future, seq, kind, deg):
        if seq != self.seq:  # superseded by a newer command
            return
        res = future.result()
        self.events.append((kind, deg, res.status, res.result))


class MainWindow(QtWidgets.QWidget):

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(node)
        self.state = 'offline'
        self.held_info = ''
        self.setWindowTitle('DYNAMIXEL 그리퍼')
        self.resize(560, 660)
        self._build()
        for key, fn in ((QtCore.Qt.Key_Space, self.grasp), (QtCore.Qt.Key_O, self.open),
                        (QtCore.Qt.Key_S, self.stop)):
            QtWidgets.QShortcut(QtGui.QKeySequence(key), self, activated=fn)
        self.slider_timer = QtCore.QTimer(self, singleShot=True, interval=250,
                                          timeout=self.slider_send)
        self.ros_timer = QtCore.QTimer(self, interval=20, timeout=self.tick)
        self.ros_timer.start()
        self.set_banner('offline', '그리퍼 연결 대기 중...')

    # ---------- layout ----------
    def _build(self):
        root = QtWidgets.QVBoxLayout(self)
        root.setContentsMargins(20, 16, 20, 16)
        root.setSpacing(12)

        title = QtWidgets.QLabel('DYNAMIXEL 2지 그리퍼')
        title.setStyleSheet('font-size: 22px; font-weight: bold;')
        sub = QtWidgets.QLabel(f'XC330-M288-T × 2  ·  잡는 힘 상한 {self.node.goal_current} mA')
        sub.setStyleSheet('color: #6b7280;')
        root.addWidget(title)
        root.addWidget(sub)

        self.banner = QtWidgets.QLabel()
        self.banner.setAlignment(QtCore.Qt.AlignCenter)
        self.banner.setMinimumHeight(90)
        self.banner.setWordWrap(True)
        root.addWidget(self.banner)

        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(10)
        self.rows = {}
        for r, m in enumerate(MOTORS):
            name = QtWidgets.QLabel(f'손가락 {r + 1}')
            name.setStyleSheet('font-weight: bold;')
            ang = QtWidgets.QProgressBar(maximum=SLIDER_MAX_DEG + 2, textVisible=False)
            ang.setFixedHeight(14)
            ang_txt = QtWidgets.QLabel('-')
            ang_txt.setMinimumWidth(70)
            cur = QtWidgets.QProgressBar(maximum=CURRENT_BAR_MA, textVisible=False)
            cur.setFixedHeight(14)
            cur.setStyleSheet('QProgressBar::chunk { background: #f97316; }')
            cur_txt = QtWidgets.QLabel('-')
            cur_txt.setMinimumWidth(70)
            grid.addWidget(name, r * 2, 0, 2, 1)
            grid.addWidget(QtWidgets.QLabel('벌림'), r * 2, 1)
            grid.addWidget(ang, r * 2, 2)
            grid.addWidget(ang_txt, r * 2, 3)
            grid.addWidget(QtWidgets.QLabel('전류'), r * 2 + 1, 1)
            grid.addWidget(cur, r * 2 + 1, 2)
            grid.addWidget(cur_txt, r * 2 + 1, 3)
            self.rows[m] = (ang, ang_txt, cur, cur_txt)
        grid.setColumnStretch(2, 1)
        box = QtWidgets.QGroupBox('실시간 상태')
        box.setLayout(grid)
        root.addWidget(box)

        btns = QtWidgets.QHBoxLayout()
        self.btn_open = self._button('벌리기\n(O)', '#2563eb', self.open)
        self.btn_grasp = self._button('잡기\n(Space)', '#16a34a', self.grasp)
        self.btn_stop = self._button('정지\n(S)', '#dc2626', self.stop)
        for b in (self.btn_open, self.btn_grasp, self.btn_stop):
            btns.addWidget(b)
        root.addLayout(btns)

        srow = QtWidgets.QHBoxLayout()
        srow.addWidget(QtWidgets.QLabel('각도'))
        self.slider = QtWidgets.QSlider(QtCore.Qt.Horizontal, minimum=0, maximum=SLIDER_MAX_DEG)
        self.slider.setFocusPolicy(QtCore.Qt.NoFocus)
        self.slider.valueChanged.connect(self.slider_changed)
        self.slider.sliderReleased.connect(self.slider_send)
        self.slider_lbl = QtWidgets.QLabel('-')
        self.slider_lbl.setMinimumWidth(40)
        srow.addWidget(self.slider, 1)
        srow.addWidget(self.slider_lbl)
        root.addLayout(srow)

        hint = QtWidgets.QLabel('둥근 물건은 두 집게 정가운데, 몸체 쪽으로 깊숙이 넣고 잡으세요. '
                                '0° = 집게 끝이 살짝 닿는 위치, 50° = 최대로 벌림.')
        hint.setWordWrap(True)
        hint.setStyleSheet('color: #6b7280; font-size: 12px;')
        root.addWidget(hint)
        root.addStretch(1)

    def _button(self, text, color, fn):
        b = QtWidgets.QPushButton(text)
        b.setFocusPolicy(QtCore.Qt.NoFocus)
        b.setMinimumHeight(80)
        b.setStyleSheet(
            f'QPushButton {{ background: {color}; color: white; font-size: 18px; '
            f'font-weight: bold; border-radius: 10px; }}'
            f'QPushButton:pressed {{ background: #111827; }}'
            f'QPushButton:disabled {{ background: #d1d5db; color: #9ca3af; }}')
        b.clicked.connect(fn)
        return b

    def set_banner(self, state, text):
        self.state = state
        fg, bg = STYLE[state]
        self.banner.setText(text)
        self.banner.setStyleSheet(
            f'background: {bg}; color: {fg}; font-size: 26px; font-weight: bold; '
            f'border-radius: 12px; padding: 8px;')

    def set_slider(self, deg):
        self.slider.blockSignals(True)
        self.slider.setValue(int(round(max(0, min(SLIDER_MAX_DEG, deg)))))
        self.slider_lbl.setText(f'{self.slider.value()}°')
        self.slider.blockSignals(False)

    # ---------- commands ----------
    def command(self, deg, kind, text):
        if not self.node.connected():
            return
        self.slider_timer.stop()
        self.node.send(deg, kind)
        self.set_banner('moving', text)

    def open(self):
        self.set_slider(OPEN_DEG)
        self.command(OPEN_DEG, 'open', '벌리는 중...')

    def grasp(self):
        self.set_slider(0)
        self.command(GRASP_DEG, 'grasp', '잡는 중...')

    def stop(self):
        # new target = where the fingers are now: motion stops and the squeeze relaxes
        deg, _ = self.node.average()
        if math.isnan(deg):
            return
        deg = max(GRASP_DEG, min(SLIDER_MAX_DEG, deg))
        self.set_slider(deg)
        self.command(deg, 'stop', '정지')

    def slider_changed(self, value):
        self.slider_lbl.setText(f'{value}°')
        if not self.slider.isSliderDown():  # click on the track / wheel: send after a pause
            self.slider_timer.start()

    def slider_send(self):
        v = self.slider.value()
        self.command(float(v), 'move', f'{v}°로 이동 중...')

    # ---------- periodic update ----------
    def tick(self):
        for _ in range(50):
            self.executor.spin_once(timeout_sec=0)
        self.update_readouts()
        while self.node.events:
            self.handle_result(*self.node.events.pop(0))
        online = self.node.connected()
        for b in (self.btn_open, self.btn_grasp, self.btn_stop):
            b.setEnabled(online)
        self.slider.setEnabled(online)
        if not online and self.state != 'offline':
            self.set_banner('offline', '그리퍼 연결 끊김\n(gripper.launch.py 실행 확인)')
        elif online and self.state == 'offline':
            deg, _ = self.node.average()
            if not math.isnan(deg):
                self.set_slider(deg)  # start the slider where the fingers really are
            self.set_banner('idle', '준비 완료')
        if self.state == 'held':
            deg, _ = self.node.average()
            if deg < LOST_DEG:
                self.set_banner('lost', '물건을 놓쳤습니다')

    def update_readouts(self):
        data = dict(self.node.fingers)
        if not data and self.node.joint:  # mock hardware: show the average on both rows
            data = {m: self.node.joint for m in MOTORS}
        for m, (ang, ang_txt, cur, cur_txt) in self.rows.items():
            if m not in data:
                continue
            deg, ma = data[m]
            ang.setValue(int(max(0, min(SLIDER_MAX_DEG + 2, round(deg)))))
            ang_txt.setText(f'{deg:+5.1f}°')
            if math.isnan(ma):
                cur_txt.setText('-')
                continue
            cur.setValue(int(min(CURRENT_BAR_MA, abs(ma))))
            cur_txt.setText(f'{abs(ma):4.0f} mA')

    def handle_result(self, kind, deg, status, result):
        if status is None:
            self.set_banner('blocked', '명령이 거부되었습니다')
            return
        if status != 4 or result is None:  # 4 = SUCCEEDED
            self.set_banner('idle', '명령이 취소되었습니다')
            return
        angle = math.degrees(result.position)
        _, ma = self.node.average()
        if kind == 'grasp':
            if result.stalled:
                cur = f', {abs(ma):.0f} mA' if not math.isnan(ma) else ''
                self.set_banner('held', f'잡았습니다 ✓\n({angle:.1f}°에서 멈춤{cur})')
            else:
                self.set_banner('empty', '빈손입니다\n(집게 사이에 아무것도 없음)')
        elif kind == 'stop':
            self.set_banner('idle', f'정지 ({angle:.1f}°)')
        elif result.stalled:
            self.set_banner('blocked', f'무언가에 막혀 멈춤 ({angle:.1f}°)')
        else:
            self.set_banner('idle', f'{deg:.0f}° 도착')


def main():
    rclpy.init(args=sys.argv)
    node = GripperNode()
    app = QtWidgets.QApplication(rclpy.utilities.remove_ros_args(sys.argv))
    app.setFont(QtGui.QFont('Noto Sans CJK KR', 12))
    win = MainWindow(node)
    win.show()
    signal.signal(signal.SIGINT, lambda *_: app.quit())  # Ctrl+C in the terminal closes the window
    ret = app.exec_()
    node.destroy_node()
    rclpy.try_shutdown()
    return ret


if __name__ == '__main__':
    sys.exit(main())
