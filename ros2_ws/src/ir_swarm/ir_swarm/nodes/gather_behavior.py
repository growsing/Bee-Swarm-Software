#!/usr/bin/env python3
"""gather_behavior 节点：聚集决策核心。

架构（v7 帧驱动记录）：
  - ir_events.csv 逐条记录本节点收到的 IrEvent，含准入前事件。
    status.csv 保持原决策行语义，末尾追加帧来源和各对端快照。
  - 帧解码（ir/event）→ 方向/模数/决策 ← 与旧 gather.py 完全一致
  - 帧间保持缓存值（不更新，等待下一帧）
  - 每个准入帧写一行 CSV（log_type=frame）。测试时仅记录，运动由定时器单独处理。
  - 默认终端面板独立以 2 Hz 刷新，滚动输出周期由 status_period 控制。
  - 无帧期间每 log_idle_period（默认 1s）兜底一行 CSV（log_type=state），
    维持丢失/边界/电量时间线
  - 记录密度天然随帧率伸缩：2.5帧/s 就 2.5 行/s，beacon 9帧/s 就 9 行/s，
    不重复、不漏帧；空闲时 1Hz 保底
"""

import math
import os
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String
from ir_swarm.experiment import STATUS_FILE, profile, write_record

from ir_swarm_interfaces.msg import (DroneState, IrDiag, IrEvent, IrStrength, PoseTarget,
                                    TxDiag, UwbPosition)

BEACON_ADDR = 0xB5AC
LOG_SLOTS = (0, 1, 2)  # 仅用于三机 CSV 的固定列，绝不作为准入条件
EVENT_COLUMNS = 'receiver_id,frame_seq,protocol,sender_id,sender_modulus,event_stamp_ns'
SNAPSHOT_COLUMNS = ','.join(
    f'peer_{i}_modulus,peer_{i}_age_ms' for i in LOG_SLOTS
) + ',other_peer_moduli'
LOG_COLUMNS = f'{EVENT_COLUMNS},{SNAPSHOT_COLUMNS}'
CONTEXT_COLUMNS = 'test_mode,uwb_valid,rx_diag_stamp_ns,tx_diag_stamp_ns,tx_total_frames'
PHASE_COLUMNS = 'tx_dms_pid,tx_phase_total,' + ','.join(
    f'peer_{i}_delta_ms,peer_{i}_phase_age_ms' for i in LOG_SLOTS
)


def _stamp_ns(msg):
    if msg is None:
        return ''
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class GatherBehaviorNode(Node):

    def __init__(self):
        super().__init__('gather_behavior')
        self.declare_parameter('mod_reliable', 4.0)
        self.declare_parameter('mod_hold', 80.0)
        self.declare_parameter('mod_retreat', 180.0)
        self.declare_parameter('move_step', 0.3)
        self.declare_parameter('yaw_search_speed', 0.2)
        self.declare_parameter('kp_dx', 0.6)
        self.declare_parameter('kp_dy', 0.6)
        self.declare_parameter('kp_dalt', 0.7)
        self.declare_parameter('kp_dyaw', 0.3)
        self.declare_parameter('field_x_min', 0.0)
        self.declare_parameter('field_x_max', 5.6)
        self.declare_parameter('field_y_min', 0.0)
        self.declare_parameter('field_y_max', 4.6)
        self.declare_parameter('boundary_margin', 0.5)
        self.declare_parameter('swarm_address', 0xAA)
        self.declare_parameter('swarm_command', 0xBB)
        self.declare_parameter('channel_dirs', ['右', '后', '左', '前'])
        self.declare_parameter('channel_angles', [90.0, 180.0, 270.0, 0.0])
        self.declare_parameter('peer_timeout', 1.0)  # 对端失联多久后退出决策 s
        # 鬼影防线：新对端编号须在窗口内连续出现 N 帧才准入
        # （beacon ID 误码翻位只会产生零星假编号，连续帧准入将其挡在外面；
        #   真实对端 ~10Hz，3 帧约 0.2~0.3s 即完成准入，无感延迟。窗口须显著
        #   小于误码帧的典型间隔，否则零星误码也能在窗口内凑齐票数）
        self.declare_parameter('peer_admit_frames', 3)   # 准入所需连续帧数
        self.declare_parameter('peer_admit_window', 0.6)  # 连续帧判定窗口 s
        self.declare_parameter('test_spin_speed', 0.2)    # 自旋测试角速度 rad/s
        #   （MAVLink NED 正值=顺时针；实机方向反了改负值即可）
        self.declare_parameter('lost_hover_s', 2.0)
        self.declare_parameter('lost_spin_s', 5.0)
        self.declare_parameter('log_period', 0.25)      # 状态机检查周期（丢失/边界判定）
        self.declare_parameter('log_idle_period', 1.0)  # 无帧时 CSV 兜底记录周期 s
        # 终端状态行刷新周期 s（0=逐帧打印）。CSV 始终逐帧记录不受影响
        self.declare_parameter('status_period', 0.5)
        # 就绪横幅显示用（set_drone.sh 会与 ir_tx 段同步更新这两项）
        self.declare_parameter('drone_id', 0)
        self.declare_parameter('mode', 'beacon')
        self.declare_parameter('log_dir', 'runs/swarm')
        self.declare_parameter('battery_warn_v', 6.7)

        p = self.get_parameter
        self.mod_reliable = float(p('mod_reliable').value)
        self.mod_hold = float(p('mod_hold').value)
        self.mod_retreat = float(p('mod_retreat').value)
        self.step = float(p('move_step').value)
        self.yaw_search = float(p('yaw_search_speed').value)
        self.kp = (float(p('kp_dx').value), float(p('kp_dy').value),
                   float(p('kp_dalt').value), float(p('kp_dyaw').value))
        self.field = (float(p('field_x_min').value), float(p('field_x_max').value),
                      float(p('field_y_min').value), float(p('field_y_max').value))
        self.margin = float(p('boundary_margin').value)
        self.swarm_address = int(p('swarm_address').value)
        self.swarm_command = int(p('swarm_command').value)
        self.dirs = [str(s) for s in p('channel_dirs').value]
        self.angles = [float(a) for a in p('channel_angles').value]
        self._peer_timeout = float(p('peer_timeout').value)
        self._admit_frames = max(1, int(p('peer_admit_frames').value))
        self._admit_window = float(p('peer_admit_window').value)
        self.lost_hover_s = float(p('lost_hover_s').value)
        self.lost_spin_s = float(p('lost_spin_s').value)
        self.batt_warn = float(p('battery_warn_v').value)
        self._idle_log_period = float(p('log_idle_period').value)
        self._last_batt_alarm = 0.0

        self.dir_to_ctrl = {
            '前': (self.step, 0.0),
            '右': (0.0, self.step),
            '后': (-self.step, 0.0),
            '左': (0.0, -self.step),
        }

        self.pub_cmd = self.create_publisher(PoseTarget, 'cmd/pose', 10)
        self.create_subscription(IrEvent, 'ir/event', self._on_event, qos_profile_sensor_data)
        self.create_subscription(IrStrength, 'ir/strength', self._on_strength, qos_profile_sensor_data)
        self.create_subscription(UwbPosition, 'uwb/position', self._on_uwb, qos_profile_sensor_data)
        self.create_subscription(DroneState, 'state/drone_state', self._on_state, 10)
        self.pub_enable = self.create_publisher(Bool, 'gather/enable', 10)
        self.create_subscription(String, 'gather/request', self._on_request, 10)
        # 通信诊断（10 Hz）：写进 CSV，让日志本身能定位断联原因
        self._diag_rx = None
        self._diag_tx = None
        self._phase_latest = {}  # 仅供日志使用，不参与准入、聚合或控制
        self._phase_start_s = None
        self.create_subscription(IrDiag, 'ir/diag', self._on_ir_diag, 10)
        self.create_subscription(TxDiag, 'tx/diag', self._on_tx_diag, 10)
        # 测试模式（供细致实验）：'hover'=悬停收发 / 'spin'=慢速顺时针自旋收发
        # 收发/日志/统计照常，按 0 发送 resume 恢复普通聚集。
        self._test_mode = ''
        self._test_spin_speed = float(p('test_spin_speed').value)
        self._tick_period = float(p('log_period').value)
        self._spin_at = None
        self._uwb_at = -math.inf

        self.enabled = False
        self.start_time = None
        self.last_peer_time = None
        self.lost_since = None
        self.boundary_active = False
        self.uwb = {'x': None, 'y': None, 'z': None, 'valid': False}
        self.batt = 0.0
        self.yaw = 0.0  # 机头偏航 rad（DroneState；1119 断联分析因无姿态数据受阻而补记）
        # 多对端缓存：对端编号 → {'signals': 四通道信号矢量, 'raw': 原始ADC, 't': 最近帧时刻}
        # （beacon 帧带对端编号；NEC 帧无编号，固定命令字共用一格=旧单对端行为）
        self._peers = {}
        # 待准入投票：对端编号 → 最近帧时刻列表（连续 N 帧才升级为正式对端）
        self._peer_votes = {}
        # stats 为聚合视图（多对端信号矢量叠加后的方向/模数，帧间保持缓存）
        # stats 与旧 gather.py 完全一致：帧解码时更新，帧间保持缓存
        self.stats = {
            'peer_dir': '无', 'pred_angle': None, 'max_reading': 0.0,
            'modulus': 0.0, 'action': '待机', 'raw_adc': [0.0] * 4,
            'signals': [0.0] * 4, 'frame_dt': 0.0,
        }
        self._decode_count = 0

        self.log_file = None
        self.event_file = None
        self.phase_file = None
        self._event_seq = 0
        self._logged_moduli = {}  # 只存接收端发布的独立模数，不参与决策
        self._banner_drone_id = int(p('drone_id').value)
        self._banner_mode = str(p('mode').value).lower()
        self._aircraft = profile(os.environ.get('IR_AIRCRAFT_JSON', ''))
        self._run_info = {'warnings': ['实验档案未保存']}
        self._open_log(str(p('log_dir').value))
        self.create_timer(self._tick_period, self._tick)
        self._last_csv_time = time.time()
        self._last_frame_t = 0.0   # 上一同类帧时刻（算帧间隔，看丢帧模式）
        # 终端状态行：固定刷新率（默认 0.5s=2行/s；status_period=0 则逐帧打印）。
        # CSV 始终逐帧记录，显示节奏与数据完整性解耦
        sp = float(p('status_period').value)
        self._status_per_frame = (sp <= 0.0)
        if not self._status_per_frame:
            self.create_timer(sp, self._tick_status)
        # 就绪横幅：启动 2.5s 后打印一次（此时 UWB/电压订阅已就位）
        self._banner_timer = self.create_timer(2.5, self._print_ready_banner)
        # 状态行素材：帧率统计 + 协议标签
        self._frame_times = deque(maxlen=32)
        self._proto = '—'
        self._console = None
        if os.environ.get('IR_CONSOLE_LOG'):
            from ir_swarm.console import Monitor
            self._console = Monitor()
            self._display_pub = self.create_publisher(String, 'gather/console', qos_profile_sensor_data)
            self.create_timer(0.5, self._display)

    def _display(self):
        """只发低频只读快照。终端故障不能中断决策或记录。"""
        try:
            msg = String()
            msg.data = self._console.snapshot(self, time.time(), time.monotonic())
            self._display_pub.publish(msg)
        except Exception as e:
            self.get_logger().warn(f'终端快照失败: {e}', throttle_duration_sec=10.0)

    def _print_ready_banner(self):
        """启动 2.5s 的一次性就绪横幅：控制就绪 + 关键状态清单。"""
        self._banner_timer.cancel()
        u = self.uwb
        if u['valid'] and u['x'] is not None:
            pos = f"UWB ({u['x']:.2f}, {u['y']:.2f}, {u['z']:.2f}) m"
        else:
            pos = 'UWB 无信号 ⚠️ 无边界保护，飞行前必须解决'
        if self.batt > 0:
            batt = f"{self.batt:.2f} V" + (' ⚠️低压!' if self.batt < self.batt_warn else ' ✓')
        else:
            batt = '无数据 ⚠️ 飞控/电池遥测未连接'
        proto = 'Beacon TDMA（每架 10Hz）' if self._banner_mode == 'beacon' else 'NEC（4Hz）'
        print('═' * 62, flush=True)
        version = self._run_info.get('software', {})
        print(f"  系统就绪  {version.get('release') or '版本待核'}  "
              f"{(version.get('code_sha256') or '')[:8]}", flush=True)
        print(f"  机身 {self._aircraft.get('aircraft_no', '待核')}  ID {self._banner_drone_id}  "
              f"{proto}  红外板 {self._aircraft.get('board_version', '--')} "
              f"{self._aircraft.get('emitter', '')}", flush=True)
        print(f'  初始位置: {pos}', flush=True)
        print(f'  电池电压: {batt}', flush=True)
        print(f'  命令: a解锁 d上锁 t起飞 l降落 g聚集 | 1悬停测试 2自旋测试', flush=True)
        print('        0恢复聚集 h停止并请求悬停 q退出并请求悬停', flush=True)
        print('═' * 62, flush=True)

    def _tick_status(self):
        """固定刷新率的终端状态行（显示节奏与 CSV 逐帧记录解耦）。"""
        if self.enabled:
            print(self._status_text(), flush=True)

    def _open_log(self, log_dir):
        try:
            body = self._aircraft.get('aircraft_no', 'unknown')
            suffix = f'_UAV{body}_ID{self._banner_drone_id}'
            base = Path(log_dir) / f"exp_{datetime.now().strftime('%Y%m%d_%H%M%S')}{suffix}"
            try:
                base.mkdir(parents=True, exist_ok=False)
            except FileExistsError:
                base = base.with_name(base.name + datetime.now().strftime('_%f'))
                base.mkdir(exist_ok=False)
            path = base / STATUS_FILE
            self.log_file = path.open('x', buffering=1, encoding='utf-8')
            self.log_file.write(
                'timestamp,elapsed_time,ch0_raw,ch1_raw,ch2_raw,ch3_raw,'
                'peer_dir,pred_angle,max_reading,modulus,action,'
                'uwb_x,uwb_y,uwb_z,in_boundary,batt_v,log_type,n_peers,sat,yaw,'
                'sig_ch0,sig_ch1,sig_ch2,sig_ch3,frame_dt,'
                'rx_hdr,rx_read,rx_blindskip,rx_peerf,rx_selff,rx_inv,rx_part,'
                'rx_duty,rx_q,rx_age,tx_steps,tx_dms,tx_pvis,'
                f'{LOG_COLUMNS},{CONTEXT_COLUMNS},{PHASE_COLUMNS}\n')
            self.get_logger().info(f'日志文件: {path}')
            path = base / 'ir_events.csv'
            self.event_file = path.open('x', buffering=1, encoding='utf-8')
            self.event_file.write(
                f'callback_time_s,{EVENT_COLUMNS},disposition,enabled,valid,repeat,is_self,'
                'address,command,ch0_raw,ch1_raw,ch2_raw,ch3_raw,'
                'sig_ch0,sig_ch1,sig_ch2,sig_ch3\n')
            self.phase_file = (base / 'tdma_phase.csv').open('x', buffering=1, encoding='utf-8')
            self.phase_file.write(
                'tx_diag_stamp_ns,receiver_id,sender_id,phase_seq,beacon_mono_s,'
                'scan_mono_s,delta_ms,gain,correction_ms,pre_enable,tx_steps\n')
        except Exception as e:
            self.get_logger().warn(f'日志创建失败: {e}')
        # 仅在建目录时记录一次。档案失败不能影响原有的逐帧日志和决策。
        if self.log_file:
            try:
                self._run_info = write_record(self, base, self._aircraft)
                if self._run_info['warnings']:
                    self.get_logger().warn('实验档案待核对 ' + ' / '.join(self._run_info['warnings']))
            except Exception as e:
                self.get_logger().warn(f'实验档案写入失败: {e}')

    def _log(self, line, stream='log_file'):
        handle = getattr(self, stream)
        if handle:
            try:
                handle.write(line + '\n')
            except Exception as e:
                # 磁盘故障只影响该日志；避免逐帧刷屏或打断控制。
                setattr(self, stream, None)
                self.get_logger().warn(f'{stream} 写入失败，停止该文件记录: {e}')
                try:
                    handle.close()
                except OSError:
                    pass

    def _record_event(self, msg, now, disposition):
        """每次 ir/event 回调恰好记一次。序号为本机日志序号，不是空口包号。"""
        self._event_seq += 1
        beacon = msg.address == BEACON_ADDR
        sender = str(msg.command) if beacon and msg.valid and not msg.repeat else ''
        stamp_ns = _stamp_ns(msg)
        common = (f'{self._banner_drone_id},{self._event_seq},'
                  f'{"beacon" if beacon else "nec"},{sender},{msg.modulus:.6f},{stamp_ns}')
        channels = ','.join(f'{v:.6f}' for arr in (msg.raw_adc, msg.strengths) for v in arr)
        self._log(f'{now:.6f},{common},{disposition},{int(self.enabled)},'
                  f'{int(msg.valid)},{int(msg.repeat)},{int(msg.is_self)},'
                  f'{msg.address},{msg.command},{channels}', 'event_file')
        return common

    def _peer_snapshot(self, now):
        """只读当前决策缓存，保留零值，未准入、已移除或无编号的对端留空。"""
        cols = []
        for pid in LOG_SLOTS:
            if pid in self._peers and pid in self._logged_moduli:
                age = (now - self._peers[pid]['t']) * 1000
                cols.extend((f'{self._logged_moduli[pid]:.6f}', f'{age:.3f}'))
            else:
                cols.extend(('', ''))
        cols.append('|'.join(f'{pid}:{self._logged_moduli[pid]:.6f}'
                             for pid in sorted(self._peers)
                             if pid not in LOG_SLOTS and pid in self._logged_moduli))
        return ','.join(cols)

    def _on_request(self, msg):
        """一个回调内完成切换。收发节点只在启停时收到开关，切测试不重抽相位。"""
        request = msg.data.strip().lower()
        if request == 'stop':
            was_enabled = self.enabled
            self.enabled = False
            self._test_mode = ''
            self._spin_at = self.lost_since = None
            self.stats['action'] = '待机'
            self.pub_enable.publish(Bool(data=False))
            if was_enabled:
                self._send_pose(0.0, 0.0, 0.0, 0.0)
            print('收发已请求停止', flush=True)
            return
        if request == 'resume':
            if not self.enabled or not self._test_mode:
                return
            mode = ''
        elif request == 'gather':
            if self.enabled:
                if self._test_mode:
                    self.get_logger().warn('测试中，按 0 恢复聚集，按 h 停止')
                return
            mode = ''
        elif request in ('hover', 'spin'):
            if self.enabled and self._test_mode == request:
                return
            mode = request
        else:
            self.get_logger().warn('忽略未知模式请求')
            return

        starting = not self.enabled
        if starting:
            if self.start_time is None:
                self.start_time = time.time()
            self.last_peer_time = None
            self._peers.clear()
            self._logged_moduli.clear()
            if self._console:
                self._console.restart()
            self._phase_latest.clear()
        self._test_mode = mode
        self.enabled = True
        self.lost_since = None
        self._spin_at = time.monotonic() if mode == 'spin' else None
        if mode or not starting:
            # 先撤销上一模式的位移或偏航增量，下一次 tick/新帧再更新。
            self._send_pose(0.0, 0.0, 0.0, 0.0)
        self.stats['action'] = {'hover': '悬停测试', 'spin': '自旋待命', '': '聚集待机'}[mode]
        if starting:
            self.pub_enable.publish(Bool(data=True))
        print('模式切换 ' + self.stats['action'], flush=True)

    def _test_tick(self, in_boundary):
        yaw = 0.0
        action = '悬停测试'
        now = time.monotonic()
        if in_boundary:
            action = '边界悬停'
        elif self._test_mode == 'spin':
            valid = (self.uwb['valid'] and 0 <= now - self._uwb_at < 1.5 and
                     all(math.isfinite(self.uwb[k]) for k in ('x', 'y', 'z')))
            if not valid:
                action = '自旋暂停-UWB'
            else:
                # set_pose 接收相对当前航向的弧度增量。调度延迟不补发大角度。
                dt = min(self._tick_period, max(0.0, now - self._spin_at))
                yaw = self._test_spin_speed * dt
                action = '自旋测试'
        if self._test_mode == 'spin':
            self._spin_at = now
        self._send_pose(0.0, 0.0, 0.0, yaw)
        self.stats['action'] = action

    # ---- 帧解码回调：多对端缓存 → 信号矢量加权聚合 → 决策 ----
    def _on_event(self, msg: IrEvent):
        if msg.is_self:
            self._record_event(msg, time.time(), 'self')
            return
        is_peer = ((msg.valid and msg.address == self.swarm_address
                    and msg.command == self.swarm_command) or msg.repeat
                   or (msg.valid and msg.address == BEACON_ADDR))
        if not is_peer:
            self._record_event(msg, time.time(), 'filtered')
            return

        now = time.time()
        self._decode_count += 1
        self._proto = '信标' if msg.address == BEACON_ADDR else 'NEC'
        self._frame_times.append(now)

        # ① 按对端编号缓存各自的信号矢量（beacon 帧编号即对端 id）
        #    鬼影防线：新编号须在窗口内连续 admit_frames 帧才准入，
        #    误码产生的零星假编号凑不齐连续帧，不会污染聚合模数
        pid = int(msg.command)
        if pid not in self._peers:
            votes = self._peer_votes.setdefault(pid, [])
            votes.append(now)
            votes[:] = [t for t in votes if now - t <= self._admit_window]
            self._peer_votes = {k: v for k, v in self._peer_votes.items()
                                if v and now - v[-1] <= self._admit_window}
            if len(votes) < self._admit_frames:
                self._record_event(msg, now, 'pending')
                return  # 单帧假编号：不缓存、不参与决策
            self._peer_votes.pop(pid, None)
        self._peers[pid] = {
            'signals': list(msg.strengths) if len(msg.strengths) == 4 else [0.0] * 4,
            'raw': list(msg.raw_adc) if len(msg.raw_adc) == 4 else [0.0] * 4,
            't': now,
        }
        # ② 过期对端退出决策（掉电/断联 peer_timeout 秒后自动降级为少一机）
        self._peers = {k: v for k, v in self._peers.items()
                       if now - v['t'] <= self._peer_timeout}

        # ③ 加权聚合：各对端信号矢量叠加（物理叠加=按信号强度自然加权，
        #    强对端主导方向，多对端同时靠近时模数合并）
        agg = [sum(v['signals'][i] for v in self._peers.values()) for i in range(4)]
        modulus = math.sqrt(sum(x * x for x in agg))
        best = max(range(4), key=lambda i: agg[i]) if agg else 0
        direction = self.dirs[best] if best < len(self.dirs) else '未知'
        angle = None
        if sum(agg) > 0:
            x = sum(agg[i] * math.cos(math.radians(self.angles[i])) for i in range(4))
            y = sum(agg[i] * math.sin(math.radians(self.angles[i])) for i in range(4))
            angle = math.degrees(math.atan2(y, x))
            if angle < 0:
                angle += 360.0

        self.stats.update({
            'peer_dir': direction,
            'pred_angle': angle,
            'max_reading': max(agg) if agg else 0.0,
            'modulus': modulus,
            'raw_adc': self._peers[pid]['raw'],
            # signals 与 raw_adc 同源（该对端），差值即可反推底噪 floor
            'signals': self._peers[pid]['signals'],
        })
        self.last_peer_time = now
        if self.lost_since is not None:
            print(f'📡 发现同类 {direction} 模={modulus:.0f} 对端{sorted(self._peers)}', flush=True)
            self.lost_since = None

        # 决策作用于聚合信号（与旧系统一致的分级逻辑）；
        # 测试模式只记录不决策（运动由 _tick 按模式固定），供细致实验
        if not self.enabled:
            self._record_event(msg, now, 'disabled')
            return
        in_boundary = self._out_of_boundary()
        if in_boundary:
            self.stats['action'] = '边界悬停'
        elif not self._test_mode:
            dx, dy, d_alt, d_yaw, action = self._decide(direction, modulus)
            self._send_pose(self.kp[0] * dx, self.kp[1] * dy,
                            self.kp[2] * d_alt, self.kp[3] * d_yaw)
            self.stats['action'] = action

        # 帧级记录：每个同类帧一行 CSV（附与上一帧的间隔）
        self.stats['frame_dt'] = (now - self._last_frame_t) if self._last_frame_t else 0.0
        self._last_frame_t = now
        event_cols = self._record_event(msg, now, 'frame')
        if self._console:
            # 只展示最近一个准入帧，避免随后到达的自收/过滤帧覆盖 ADC。
            self._console.raw = self._peers[pid]['raw']
            self._console.sender = pid if msg.address == BEACON_ADDR and msg.valid and not msg.repeat else None
        if msg.address == BEACON_ADDR and msg.valid and not msg.repeat:
            self._logged_moduli[pid] = msg.modulus
            if self._console:
                self._console.peers[pid] = (time.monotonic(), msg.modulus)
        else:
            self._logged_moduli.pop(pid, None)  # NEC 命令字不是机号
        self._write_csv(now, in_boundary, 'frame', event_cols)
        self._last_csv_time = now

    # ---- 通信诊断（1Hz，进 CSV）----
    def _on_ir_diag(self, msg: IrDiag):
        self._diag_rx = msg
        if self._console:
            self._console.rx = time.monotonic()

    def _on_tx_diag(self, msg: TxDiag):
        self._diag_tx = msg
        if self._console:
            self._console.tx = time.monotonic()
        if self._phase_start_s != msg.phase_start_s:
            self._phase_latest.clear()
            self._phase_start_s = msg.phase_start_s
        count = len(msg.phase_peer_ids)
        if not count:
            return
        batch = (msg.phase_peer_ids, msg.phase_beacon_s, msg.phase_scan_s,
                 msg.phase_delta_ms, msg.phase_gain)
        if any(len(values) != count for values in batch) or msg.phase_total < count:
            self.get_logger().warn('TDMA 相位诊断批次不完整，跳过该批')
            return
        stamp = _stamp_ns(msg)
        lines = []
        for seq, (pid, pt, scan, delta, gain) in enumerate(
                zip(*batch), start=msg.phase_total - count + 1):
            # 停启交界处保留观测原貌，但不把启用前的共享文件当成新鲜信标。
            old = pt < msg.phase_start_s or scan < msg.phase_start_s
            if not old:
                self._phase_latest[pid] = (pt, delta)
            lines.append(f'{stamp},{self._banner_drone_id},{pid},{seq},{pt:.6f},'
                         f'{scan:.6f},{delta:.6f},{gain:.1f},{delta * gain:.6f},'
                         f'{int(old)},{msg.total_steps}')
        self._log('\n'.join(lines), 'phase_file')

    def _phase_cols(self):
        """tx_dms_pid 标识原 tx_dms。快照年龄从信标帧头算起，2 秒过期。"""
        tx = self._diag_tx
        if tx is None:
            return ',' * PHASE_COLUMNS.count(',')
        pid = tx.last_delta_peer_id
        cols = [str(pid) if pid >= 0 else '', str(tx.phase_total)]
        now = time.monotonic()
        for slot in LOG_SLOTS:
            sample = self._phase_latest.get(slot)
            if sample is not None and 0 <= now - sample[0] < 2.0:
                cols.extend((f'{sample[1]:.6f}', f'{(now - sample[0]) * 1000:.3f}'))
            else:
                cols.extend(('', ''))
        return ','.join(cols)

    def _diag_cols(self):
        """CSV 末尾的 13 个通信诊断列。无数据时写 -1（区别于有含义的 0）。

        判读要点（详见 通信参数表.md）：
          rx_hdr=0                    → 这 1s 没检测到帧头：对端没发 / 光没到 / 前端失效
          rx_hdr>0 且 rx_inv 高        → 有光但解不出：时序漂移 / 误码 / 干扰
          rx_selff>0 且 rx_peerf=0     → 只收到自家回波：相位错或被聋区盖住
          rx_q 持续增长                 → 解码跟不上（线程积压）
          rx_age>1000ms                → 接收线程卡死（电气/GPIO 异常，不是通信问题）
          tx_steps 在增长而 rx_peerf=0  → 聋区自解在反复尝试、相位一直没对上
        """
        r, t = self._diag_rx, self._diag_tx
        if r:
            rp = (f"{r.n_headers},{r.n_read},{r.n_blind_skip},{r.n_peer},{r.n_self},"
                  f"{r.n_invalid},{r.n_partial},{r.blind_duty:.2f},"
                  f"{r.queue_depth},{r.thread_age_ms:.0f}")
        else:
            rp = '-1,-1,-1,-1,-1,-1,-1,-1,-1,-1'
        tp = f"{t.total_steps},{t.last_delta_ms:.1f},{t.peers_visible}" if t else '-1,-1,-1'
        return f"{rp},{tp}"

    def _on_strength(self, msg: IrStrength):
        if self._console and len(msg.noise_floor) == 4:
            self._console.floor = list(msg.noise_floor)
        if len(msg.channels) == 4:
            self.stats['raw_adc'] = [float(v) for v in msg.channels]

    def _on_uwb(self, msg: UwbPosition):
        self._uwb_at = time.monotonic()
        if self._console:
            self._console.uwb = self._uwb_at
        self.uwb = {'x': msg.x, 'y': msg.y, 'z': msg.z, 'valid': msg.valid}

    def _on_state(self, msg: DroneState):
        if self._console:
            self._console.battery = time.monotonic()
        self.batt = msg.battery_voltage
        self.yaw = msg.yaw

    def _decide(self, direction, modulus):
        if modulus < self.mod_reliable or direction == '未知':
            return 0.0, 0.0, 0.0, self.yaw_search, f'搜寻 模={modulus:.2f}'
        base = self.dir_to_ctrl.get(direction, (0.0, 0.0))
        if modulus > self.mod_retreat:
            return -base[0], -base[1], 0.0, 0.0, f'远离{direction}'
        if modulus > self.mod_hold:
            return 0.0, 0.0, 0.0, 0.0, f'保持{direction}'
        return base[0], base[1], 0.0, 0.0, f'靠近{direction}'

    def _out_of_boundary(self):
        u = self.uwb
        if not (u['valid'] and u['x'] is not None):
            return False
        x_min, x_max, y_min, y_max = self.field
        return (u['x'] < x_min + self.margin or u['x'] > x_max - self.margin or
                u['y'] < y_min + self.margin or u['y'] > y_max - self.margin)

    def _send_pose(self, dx, dy, d_alt, d_yaw):
        msg = PoseTarget()
        msg.dx = float(dx)
        msg.dy = float(dy)
        msg.d_alt = float(d_alt)
        msg.d_yaw = float(d_yaw)
        self.pub_cmd.publish(msg)

    # ---- 250ms tick：丢失 / 边界 / 电量 / 日志（与旧系统一致）----
    def _tick(self):
        now = time.time()
        in_boundary = self.enabled and self._out_of_boundary()

        # 低电量危险警报（红色高亮，1s 节流；独立于聚集开关；
        # 台架无飞控数据时 batt=0，不误报）
        if 0.0 < self.batt < self.batt_warn:
            if now - self._last_batt_alarm >= 1.0:
                self._last_batt_alarm = now
                print(f"\033[91m\033[1m[{time.strftime('%H:%M:%S')}] "
                      f"!!! 电量危险 ({self.batt:.2f}V < {self.batt_warn:.2f}V) !!! "
                      f"请立即降落 !!!\033[0m", flush=True)
        else:
            self._last_batt_alarm = 0.0

        if in_boundary and not self.boundary_active:
            self.boundary_active = True
            print(f"🚨 边界警报！位置({self.uwb['x']:.2f},{self.uwb['y']:.2f})，强制悬停！", flush=True)
        elif not in_boundary:
            self.boundary_active = False

        # ── 测试模式（收发保持，运动固定；边界保护仍然最高优先）──
        if self.enabled and self._test_mode:
            self._test_tick(in_boundary)

        if self.enabled and not self._test_mode:
            if in_boundary:
                self._send_pose(0.0, 0.0, 0.0, 0.0)
                self.stats['action'] = '边界悬停'
            elif self.last_peer_time is None or now - self.last_peer_time > self.lost_hover_s:
                if self.lost_since is None:
                    self.lost_since = now
                    self._send_pose(0.0, 0.0, 0.0, 0.0)
                    self.stats['action'] = '丢失-悬停'
                    self.stats.update({'peer_dir': '无', 'max_reading': 0.0, 'modulus': 0.0,
                                       'pred_angle': None})
                    print('🔍 丢失目标', flush=True)
                elif now - self.lost_since >= self.lost_spin_s:
                    self._send_pose(0.0, 0.0, 0.0, self.yaw_search)
                    self.stats['action'] = f"丢失-自旋({now - self.lost_since:.0f}s)"

        # 无帧兜底：log_idle_period 内没有任何帧时低频记一行 state，
        # 维持丢失/边界/电量时间线（有帧时按帧记录，密度随帧率伸缩）
        if self.enabled and now - self._last_csv_time >= self._idle_log_period:
            self._write_csv(now, in_boundary, 'state')
            self._last_csv_time = now

    def _status_text(self):
        """紧凑状态行（随每帧打印；含最近 1s 实时帧率）。"""
        now = time.time()
        rate = sum(1 for t in self._frame_times if now - t <= 1.0)
        elapsed = now - self.start_time if self.start_time else 0.0
        u = self.uwb
        pos = f"({u['x']:.1f},{u['y']:.1f})" if u['valid'] else '无'
        angle = f"{int(self.stats['pred_angle'])}°" if self.stats['pred_angle'] is not None else ''
        raw = self.stats['raw_adc']
        batt = f"{self.batt:.2f}V" if self.batt > 0 else '无'
        warn = ' ⚠️低压!' if 0 < self.batt < self.batt_warn else ''
        sat = sum(1 for v in raw if v >= 1020)
        satm = f' 饱和{sat}端!' if sat else ''
        return (f"[{time.strftime('%H:%M:%S')}] ⏱{elapsed:.0f}s "
                f"对端{sorted(self._peers)} {self.stats['peer_dir']}{angle} 模={self.stats['modulus']:.0f} "
                f"{self.stats['action']} | "
                f"{self._proto} {rate}/s #{self._decode_count} | "
                f"UWB{pos} 电{batt} "
                f"ADC[{','.join(str(int(v)) for v in raw)}]{satm}{warn}")

    def _write_csv(self, now, in_boundary, log_type, event_cols=None):
        """写一行 CSV：log_type=frame 随帧记录，state 为无帧兜底。

        frame 行同时打印终端状态行——接收一帧打一行，实验过程直观可见。
        """
        elapsed = now - self.start_time if self.start_time else 0.0
        u = self.uwb
        uwb_xyz = [(f'{u[k]:.2f}' if (u['valid'] and u[k] is not None) else '')
                   for k in ('x', 'y', 'z')]
        pred = f"{self.stats['pred_angle']:.2f}" if self.stats['pred_angle'] is not None else '0.00'
        raw = self.stats['raw_adc']
        sig = self.stats.get('signals') or [0.0] * 4   # state 行沿用末帧缓存
        csv = (f"{datetime.now().strftime('%H:%M:%S.%f')[:-3]},{elapsed:.2f},"
               f"{raw[0]:.2f},{raw[1]:.2f},{raw[2]:.2f},{raw[3]:.2f},"
               f"{self.stats['peer_dir']},{pred},{self.stats['max_reading']:.2f},"
               f"{self.stats['modulus']:.2f},{self.stats['action']},"
               f"{uwb_xyz[0]},{uwb_xyz[1]},{uwb_xyz[2]},"
               f"{'YES' if in_boundary else 'NO'},{self.batt:.2f},{log_type},{len(self._peers)},"
               f"{sum(1 for v in raw if v >= 1020)},{self.yaw:.3f},"
               f"{','.join(f'{v:.1f}' for v in sig)}," 
               f"{self.stats.get('frame_dt', 0.0):.3f},{self._diag_cols()}")
        if event_cols is None:
            # state 保留旧列语义，新帧及快照字段一律空白，避免把缓存当作测量。
            suffix = str(self._banner_drone_id) + ',' * LOG_COLUMNS.count(',')
        else:
            suffix = f'{event_cols},{self._peer_snapshot(now)}'
        # 同一份 10 Hz 诊断可能被多行复用，留原始发布时间以便去重。
        tx_count = self._diag_tx.total_frames if self._diag_tx is not None else ''
        self._log(f'{csv},{suffix},{self._test_mode},{int(u["valid"])},'
                  f'{_stamp_ns(self._diag_rx)},{_stamp_ns(self._diag_tx)},{tx_count},'
                  f'{self._phase_cols()}')
        if log_type == 'frame' and self._status_per_frame:
            print(self._status_text(), flush=True)

    def destroy_node(self):
        for handle in (self.log_file, self.event_file, self.phase_file):
            if handle is None:
                continue
            try:
                handle.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GatherBehaviorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
