#!/usr/bin/env python3
"""ir_rx 节点：极简红外接收（v5 — 匹配旧系统单线程架构）。

只有一个专用帧接收线程（ir_hw.IrReceiver 内部），帧内同步采 ADC。
无连续采样线程、无回调、无额外定时器——消除一切 GIL 竞争源。

底噪：开机校准一次（专用线程，校准完成后退出）。
ADC 显示：来自最近一帧的帧内采样（与旧系统一致：帧间保持缓存）。
"""

import math
import sys
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool

from ir_swarm.drivers.beacon import decode_beacon, BEACON_ADDR
from ir_swarm.drivers.ir_hw import IrReceiver, decode_pulses, busy_write, peer_write
from ir_swarm_interfaces.msg import IrDiag, IrEvent, IrStrength, TxWindow


class IrRxNode(Node):

    def __init__(self):
        super().__init__('ir_rx')
        self.declare_parameter('chip', 4)
        self.declare_parameter('ir_gpio', 22)
        self.declare_parameter('spi_bus', 0)
        self.declare_parameter('spi_device', 0)
        self.declare_parameter('spi_speed', 1000000)
        self.declare_parameter('nec_tolerance_us', 500.0)
        self.declare_parameter('idle_timeout_us', 50000.0)
        self.declare_parameter('channel_dirs', ['右', '后', '左', '前'])
        self.declare_parameter('channel_angles', [90.0, 180.0, 270.0, 0.0])
        self.declare_parameter('self_shield', False)
        self.declare_parameter('verbose', False)
        self.declare_parameter('noise_floor_init', 585.0)
        self.declare_parameter('noise_cal_s', 3.0)
        self.declare_parameter('blind_guard_s', 0.005)     # 盲窗前移量（补偿 TxWindow 的 DDS 延迟）
        self.declare_parameter('blind_afterglow_s', 0.02)  # 发射后 AGC 余辉（TSOP 实测恢复约 20ms）

        p = self.get_parameter
        self.chip = int(p('chip').value)
        self.dirs = [str(s) for s in p('channel_dirs').value]
        self.angles = [float(a) for a in p('channel_angles').value]
        self.tolerance = float(p('nec_tolerance_us').value)
        self._verbose = bool(p('verbose').value)
        self._shield = bool(p('self_shield').value)
        self._blind_guard = float(p('blind_guard_s').value)
        self._afterglow = float(p('blind_afterglow_s').value)

        # ---- 底噪校准（一次性线程，完成后退出）----
        self._floor = [float(p('noise_floor_init').value)] * 4
        self._cal_duration = max(0.0, float(p('noise_cal_s').value))

        # ---- 接收器（唯一常驻线程）----
        self._tx_windows = deque(maxlen=64)
        self._blind_skips = 0  # 盲窗内检测到帧头的次数（须在接收线程启动前定义）
        self.rx = IrReceiver(
            chip=self.chip,
            ir_gpio=int(p('ir_gpio').value),
            spi_bus=int(p('spi_bus').value),
            spi_device=int(p('spi_device').value),
            spi_speed=int(p('spi_speed').value),
            idle_timeout_us=float(p('idle_timeout_us').value),
            skip_cb=None if self._shield else self._skip_if_blind,
            frame_start_cb=self._on_frame_start)

        # ---- ROS 接口（最轻量）----
        self.pub_ready = self.create_publisher(Bool, 'rx/ready', 10)
        self.pub_event = self.create_publisher(IrEvent, 'ir/event', qos_profile_sensor_data)
        self.pub_strength = self.create_publisher(IrStrength, 'ir/strength', qos_profile_sensor_data)
        self.create_subscription(TxWindow, 'tx/window', self._on_tx_window, 10)
        # 聚集开关联动：未按 g 前不解码不发布（静默期只排空帧队列）
        self._active = False
        self.create_subscription(Bool, 'gather/enable', self._on_gather_enable, 10)
        # 定时器 93ms：只在有帧时才做处理和发布（无帧时仅盲窗占空比采样）。
        # 周期故意避开 100ms——与 beacon 的 100ms 发射周期同频会把占空比
        # 采样锁死在同一相位，读出恒 0% 的假盲窗（NEC 周期 250ms 无此问题）
        self.create_timer(0.093, self._poll_and_publish)

        # ---- 统计 ----
        self._invalid_count = 0
        self._c_peer = 0
        self._c_self = 0
        self._c_partial = 0
        self._last_frame_info = None  # 最近一帧的 ADC/方向/模数（用于显示）
        # 盲窗占空比采样 + 10s 周期统计打印（验证盲窗参数用）
        self._frames_total = 0
        self._duty_samples = 0
        self._duty_blind = 0
        self._stat_base = (0, 0, 0, 0, 0)  # (读帧, 同类, 自收, 无效, 残帧) 上次打印时快照
        self._hdr_base = 0                 # 帧头数上次打印时的累计值（📊 增量用）
        self._stat_last = time.time()
        self.create_timer(10.0, self._print_stats)

        # ---- 诊断发布（10 Hz 增量 → CSV 每帧一行都是新数据）----
        # 关键：n_headers=0 → 没光/没帧头；>0 但 n_peer=0 → 有光解不出或只收到自收
        # 窗口 = 0.1s（一个 TDMA 周期量级），能把断联定位到单帧时刻
        self.pub_diag = self.create_publisher(IrDiag, 'ir/diag', 10)
        self._diag_base = None          # 上次发布时的累计基线 (hdr, skip, read, peer, self, inv, part)
        # 盲窗占空比用滑动窗口（10 次 93ms 采样 ≈ 1s），避免 0.1s 窗口读出 0/1 跳变
        self._duty_hist = deque(maxlen=10)
        self.create_timer(0.1, self._publish_diag)

        # ---- 校准线程（启动后运行一次，完成后通知 ir_tx 并退出）----
        if self._cal_duration > 0:
            self._cal_thread = __import__('threading').Thread(
                target=self._calibrate, daemon=True)
            self._cal_thread.start()
        else:
            self._signal_ready()

        self.get_logger().info(
            f'ir_rx 就绪: chip={self.chip} 方向={self.dirs}')

    def _calibrate(self):
        """一次性底噪校准（此时 ir_tx 尚未发射，采样纯净）。"""
        cal_sums = [0.0] * 4
        cal_count = 0
        cal_start = time.time()
        last_progress = cal_start
        while time.time() - cal_start < self._cal_duration:
            time.sleep(0.01)
            try:
                vals = [float(v) for v in self.rx.read_adc_all()]
            except Exception:
                continue
            for i in range(4):
                cal_sums[i] += vals[i]
            cal_count += 1
            now = time.time()
            if now - last_progress >= 1.0:
                avg = [cal_sums[i] / max(1, cal_count) for i in range(4)]
                print(f"[{time.strftime('%H:%M:%S')}] 底噪校准 {now - cal_start:.0f}/{self._cal_duration:.0f}s "
                      f"CH={[int(a) for a in avg]}", flush=True)
                last_progress = now
        if cal_count > 0:
            for i in range(4):
                self._floor[i] = cal_sums[i] / cal_count
        print(f"[{time.strftime('%H:%M:%S')}] ✅ 底噪: CH0={self._floor[0]:.0f} "
              f"CH1={self._floor[1]:.0f} CH2={self._floor[2]:.0f} CH3={self._floor[3]:.0f}",
              flush=True)
        self._signal_ready()

    def _signal_ready(self):
        msg = Bool()
        msg.data = True
        self.pub_ready.publish(msg)

    def _in_tx_blind(self):
        """自家发射窗口（前移 guard、后延 AGC 余辉）内返回 True。

        盲窗总长 ≈ guard + 发射窗 + 余辉，直接决定丢帧率：
        对方 4Hz 发射时 同类帧率 ≈ 4 × (1 - 盲窗占空比)。
        """
        now = time.monotonic()
        for ws, we in self._tx_windows:
            if ws - self._blind_guard <= now <= we + self._afterglow:
                return True
        return False

    def _skip_if_blind(self):
        """接收线程的 skip 回调：盲窗内跳过读帧并计数。"""
        if self._in_tx_blind():
            self._blind_skips += 1
            return True
        return False

    def _on_frame_start(self):
        """锁帧开始：写忙标志供 ir_tx 做 CSMA 避让。

        读帧上界 ≈ 68ms 帧 + 50ms 空闲判定，写 0.13s 留余量。
        写文件发生在引导码 9ms 内，不打断边沿计时。
        """
        busy_write(time.monotonic() + 0.13)

    def _on_gather_enable(self, msg):
        self._active = bool(msg.data)

    def _on_tx_window(self, msg):
        self._tx_windows.append((msg.start, msg.end))
        # 短发射窗（≤20ms）= beacon 模式：自动适配两个接收参数——
        # ① 帧空闲判定收紧到 3ms（否则相邻时槽两帧被并成一帧、双双丢失）
        # ② AGC 余辉收窄到 10ms（6.6ms 短帧的 TSOP 恢复远快于 NEC 68ms 帧，
        #    20ms 是给 NEC 留的余量；收窄后盲窗 33→23ms，时槽 40ms 的锁定
        #    裕度从 7ms 提到 17ms，互换态死锁概率同步下降。若 📊 自收>0 再调回）
        if msg.end - msg.start <= 0.02:
            self.rx.idle_timeout_us = 3000.0
            self._afterglow = 0.010

    # ---- 唯一的工作定时器：取帧 + 解码 + 发布 ----
    def _poll_and_publish(self):
        # 盲窗占空比采样（借本定时器 100ms 一次，无帧时也照常采）
        self._duty_samples += 1
        in_blind = self._in_tx_blind()
        self._duty_hist.append(1 if in_blind else 0)
        if in_blind:
            self._duty_blind += 1

        frames = self.rx.poll_frames()
        if not self._active:
            return  # 静默期（未按 g）：帧排空后直接丢弃，不解码不发布
        if not frames:
            return  # 无帧时不做任何 ROS 发布（仅上面的占空比采样）
        self._frames_total += len(frames)

        for frame in frames:
            result = decode_pulses(frame['pulses'], self.tolerance)
            is_beacon = False
            if result is None:
                beacon_result = decode_beacon(frame['pulses'])
                if beacon_result is not None:
                    is_beacon = True
                    result = {'address': BEACON_ADDR,
                              'command': beacon_result['drone_id'],
                              'valid': True, 'repeat': False}
                else:
                    self._invalid_count += 1
                    continue
            if not result.get('valid', False) and not result.get('repeat', False):
                # 残帧：引导码捕获但数据位不足 32 位（多半被本机发射踩掉了尾巴）
                self._c_partial += 1

            mono_s = frame.get('mono_start')
            mono_e = frame.get('mono_end')

            # 用帧内采样（与旧系统一致：帧头引导码期间的 ADC）
            frame_samples = frame.get('samples', [])
            if frame_samples:
                raw = [max(s[i] for s in frame_samples) for i in range(4)]
                signals = [max(0.0, raw[i] - self._floor[i]) for i in range(4)]
                modulus = math.sqrt(sum(v * v for v in signals))
            else:
                raw, signals, modulus = [0.0] * 4, [0.0] * 4, 0.0

            # 自收判定
            is_self = False
            if not self._shield and mono_s is not None:
                for ws, we in self._tx_windows:
                    if (ws - 0.01) <= mono_s <= (we + 0.01):
                        is_self = True
                        break

            # 萤火虫同步：把同类信标（非自收）的到达时刻交给 ir_tx 做相位对齐
            if is_beacon and not is_self and mono_s is not None:
                peer_write(result.get('command') or 0, mono_s)

            # 方向/角度
            best = max(range(4), key=lambda i: signals[i]) if signals else 0
            direction = self.dirs[best] if best < len(self.dirs) else '未知'
            pred_angle = 0.0
            total = sum(signals)
            if total > 0:
                x = sum(signals[i] * math.cos(math.radians(self.angles[i])) for i in range(4))
                y = sum(signals[i] * math.sin(math.radians(self.angles[i])) for i in range(4))
                angle = math.degrees(math.atan2(y, x))
                pred_angle = angle + 360.0 if angle < 0 else angle

            # 发布事件
            msg = IrEvent()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.address = int(result.get('address') or 0)
            msg.command = int(result.get('command') or 0)
            msg.valid = bool(result.get('valid', False))
            msg.repeat = bool(result.get('repeat', False))
            msg.direction = direction
            msg.predicted_angle = pred_angle
            msg.modulus = modulus
            msg.strengths = [float(v) for v in signals]
            msg.raw_adc = [float(v) for v in raw]
            msg.is_self = is_self
            self.pub_event.publish(msg)

            # 缓存最近帧信息（用于 strength 话题显示）
            self._last_frame_info = {
                'raw': raw, 'signals': signals, 'modulus': modulus,
                'direction': direction, 'is_self': is_self,
            }

            if msg.valid and not msg.repeat:
                if is_self:
                    self._c_self += 1
                else:
                    self._c_peer += 1

            # 发布带数据的 strength
            self._publish_frame_strength(raw, signals, modulus)

    def _publish_frame_strength(self, raw, signals, modulus):
        msg = IrStrength()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.channels = [float(v) for v in raw]
        msg.signals = [float(v) for v in signals]
        msg.noise_floor = [float(f) for f in self._floor]
        msg.modulus = float(modulus)
        self.pub_strength.publish(msg)

    def _publish_diag(self):
        """10 Hz 发布接收链路诊断（0.1s 增量），gather_behavior 随帧写入 CSV。

        这是定位"飞行中间歇断联"的核心仪表：CSV 每一行都能回答
        "这 1 秒里收到了什么、卡在哪一层"。
        """
        snap = self.rx.diag_snapshot()
        cur = (snap['hdr'], snap['skip'], snap['read'],
               self._c_peer, self._c_self, self._invalid_count, self._c_partial)
        base = self._diag_base
        self._diag_base = cur
        if base is None:
            delta = (0,) * 7   # 首帧无基线，发布全 0（避免把启动前的累计当成 1s 增量）
        else:
            delta = tuple(c - b for c, b in zip(cur, base))

        m = IrDiag()
        m.header.stamp = self.get_clock().now().to_msg()
        m.n_headers = max(0, delta[0])
        m.n_blind_skip = max(0, delta[1])
        m.n_read = max(0, delta[2])
        m.n_peer = max(0, delta[3])
        m.n_self = max(0, delta[4])
        m.n_invalid = max(0, delta[5])
        m.n_partial = max(0, delta[6])
        m.blind_duty = ((sum(self._duty_hist) / len(self._duty_hist))
                        if self._duty_hist else 0.0)
        m.queue_depth = int(snap['queue'])
        m.thread_age_ms = float(snap['beat_age_ms'])
        self.pub_diag.publish(m)

    def _print_stats(self):
        """每 10s 打印一行接收统计（验证盲窗参数的核心读数）。"""
        now = time.time()
        dt = max(0.001, now - self._stat_last)
        self._stat_last = now
        duty = 100.0 * self._duty_blind / self._duty_samples if self._duty_samples else 0.0
        snap = self.rx.diag_snapshot()
        cur = (self._frames_total, self._c_peer, self._c_self, self._invalid_count, self._c_partial)
        d_frames = cur[0] - self._stat_base[0]
        d_peer = cur[1] - self._stat_base[1]
        d_self = cur[2] - self._stat_base[2]
        d_inv = cur[3] - self._stat_base[3]
        d_par = cur[4] - self._stat_base[4]
        # 帧头数增量：与读帧的差值 = 盲窗跳过；n_hdr=0 说明这段时间一个帧头都没检测到
        d_hdr = snap['hdr'] - self._hdr_base
        self._hdr_base = snap['hdr']
        self._stat_base = cur
        self._duty_samples = 0
        self._duty_blind = 0
        skips = self._blind_skips
        self._blind_skips = 0
        q = snap['queue']
        print(f"[{time.strftime('%H:%M:%S')}] 📊 {dt:.0f}s 盲窗{duty:.0f}% | "
              f"帧头{d_hdr} 读帧{d_frames} 同类{d_peer}({d_peer / dt:.2f}/s) "
              f"自收{d_self} 残帧{d_par} 无效{d_inv} 盲跳{skips} 队列{q}", flush=True)

    def destroy_node(self):
        try:
            self.rx.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    sys.setswitchinterval(0.001)  # 收紧 GIL 切换（1ms），降低帧计时被打断的概率
    rclpy.init(args=args)
    node = IrRxNode()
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
