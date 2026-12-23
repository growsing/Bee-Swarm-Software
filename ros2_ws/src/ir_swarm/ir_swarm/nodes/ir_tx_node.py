#!/usr/bin/env python3
"""ir_tx 节点：红外发射（支持 NEC 与短信标两种协议）。

NEC 模式（默认）：
  0.25s 周期广播 NEC 帧，含随机抖动与 CSMA 避让（已通过双机验证）。

Beacon TDMA 模式（大规模集群）：
  短信标帧 ~5.4ms，TDMA 时隙 8ms。
  drone_id k 在 cycle 内的发射时刻 = k * slot_width_ms。
  cycle = max(slots * slot_width, min_cycle_ms)。
  50 架时 cycle=400ms（2.5Hz/架），10 架时 cycle=100ms（10Hz/架）。

两种模式可共存于代码中，通过 params.yaml 的 mode 参数切换。
"""

import os
import random
import time
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

from ir_swarm.drivers.beacon import send_beacon, BEACON_ADDR
from ir_swarm.drivers.ir_hw import NecTransmitter, busy_until, peer_read
from ir_swarm_interfaces.msg import TxDiag, TxWindow


class IrTxNode(Node):

    def __init__(self):
        super().__init__('ir_tx')
        # ---- 通用参数 ----
        self.declare_parameter('mode', 'nec')          # 'nec' | 'beacon'
        self.declare_parameter('pwm_channel', 0)       # GPIO12
        self.declare_parameter('pwm_chip', 0)
        self.declare_parameter('pwm_freq', 38000)
        self.declare_parameter('pwm_duty', 50)
        self.declare_parameter('boost_priority', True)
        # ---- NEC 模式参数 ----
        self.declare_parameter('interval', 0.25)
        self.declare_parameter('interval_jitter', 0.05)
        self.declare_parameter('address', 0xAA)
        self.declare_parameter('command', 0xBB)
        self.declare_parameter('pre_window_s', 0.075)  # 发射预告窗时长 s
        # ---- Beacon TDMA 模式参数 ----
        self.declare_parameter('drone_id', 0)            # 0~15（4bit，TDMA 时槽号）
        self.declare_parameter('tdma_slots', 50)         # 总时槽数（集群最大规模）
        self.declare_parameter('tdma_slot_width_ms', 8.0)  # 每时槽宽度 ms
        self.declare_parameter('tdma_min_cycle_ms', 100.0)  # 最小周期 ms（防止过快）
        self.declare_parameter('deaf_reroll_cycles', 5)  # 聋区自解：N 个周期无同类信标即相位步进

        p = self.get_parameter
        self.mode = str(p('mode').value).lower()
        self.address = int(p('address').value)
        self.command = int(p('command').value)
        self.drone_id = int(p('drone_id').value)

        if p('boost_priority').value:
            try:
                os.nice(-20)
                self.get_logger().info('进程优先级已提升 (nice -20)')
            except OSError:
                self.get_logger().warn('nice(-20) 需要 root，未提升优先级')

        self.tx = NecTransmitter(
            pwm_channel=int(p('pwm_channel').value),
            pwm_chip=int(p('pwm_chip').value),
            pwm_freq=int(p('pwm_freq').value),
            duty=int(p('pwm_duty').value))

        # 无线电静默：未按 g（gather/enable=True）前不发射
        self.enabled = False
        self.create_subscription(Bool, 'gather/enable', self._on_enable, 10)
        self.pub_window = self.create_publisher(TxWindow, 'tx/window', 10)

        self._stat_count = 0
        self._last_stat = time.time()

        # 等待 ir_rx 底噪校准完成（rx/ready）后才启动发射，确保校准期间无红外干扰
        self._rx_ready = False
        self.create_subscription(Bool, 'rx/ready', self._on_rx_ready, 10)
        self._pending_params = p  # 缓存参数引用，rx/ready 后用于初始化发射定时器

    # ---- rx/ready 回调：底噪校准完成后启动发射 ----
    def _on_rx_ready(self, msg):
        if msg.data and not self._rx_ready:
            self._rx_ready = True
            p = self._pending_params
            if self.mode == 'beacon':
                self._init_beacon_tdma(p)
            else:
                self._init_nec(p)

    # ---- NEC 模式初始化 ----
    def _init_nec(self, p):
        self.interval = float(p('interval').value)
        self.jitter = max(0.0, float(p('interval_jitter').value))
        self.pre_window_s = float(p('pre_window_s').value)
        self.create_timer(self.interval, self._tick_nec)
        self.get_logger().info(
            f'ir_tx 就绪 [NEC]: 每 {self.interval}s 发送 0x{self.address:02X}/0x{self.command:02X}'
            '（按 g 启动聚集后才开始发射）')

    # ---- Beacon TDMA 模式初始化 ----
    def _init_beacon_tdma(self, p):
        slots = max(1, int(p('tdma_slots').value))
        slot_w = float(p('tdma_slot_width_ms').value)
        min_cycle = float(p('tdma_min_cycle_ms').value)
        self.cycle_ms = max(slots * slot_w, min_cycle)
        self.my_slot_offset = (self.drone_id * slot_w) / 1000.0  # 转秒
        self.cycle_s = self.cycle_ms / 1000.0
        self.slot_w_s = slot_w / 1000.0
        self._tdma_slots = slots  # 萤火虫防幻影：超出时槽数的 peer 编号必是误码帧

        # TDMA 定时器：以 cycle 为周期检查是否到了自己的时槽
        self._cycle_start = time.monotonic()
        self._last_cycle_idx = -1
        self._fired_this_cycle = False
        self._peer_last = {}     # 萤火虫：各对端已处理的信标时刻
        self._peer_wall = {}     # 各对端最近信标的墙钟（状态显示用）
        self._ff_deltas = {}     # 各对端最近相位残差（显示用）
        # ---- 发射侧诊断（10 Hz 发布进 CSV，判断断联是否与相位相关）----
        self._total_steps = 0    # 累计聋区相位步进次数（🎲）
        self._total_frames = 0   # 累计发射帧数（_stat_count 每 5s 清零，不能当累计）
        self._last_delta_ms = 0.0  # 最近一次相位残差 ms
        # 只做观测。同步路径不写盘、不逐帧发布，保留同一诊断周期内的多次更新。
        self._phase_batch = deque(maxlen=128)
        self._phase_total = 0
        self._phase_start_s = 0.0
        self._last_delta_peer_id = -1
        self.pub_diag = self.create_publisher(TxDiag, 'tx/diag', 10)
        self.create_timer(0.1, self._publish_diag)
        self._ff_scan_t = 0.0    # 对端文件扫描节流（50ms，防多文件×1kHz IO）
        self._ff_log_t = 0.0
        self._last_peer_wall = 0.0  # 任意对端最近信标的墙钟（聋区自解用）
        self._enable_t = 0.0         # 本次启用时刻
        self._reroll_cycles = max(2, int(p('deaf_reroll_cycles').value))
        # 检测窗口随周期自适应：5 周期 = 100ms 周期下 0.5s（实测自然沉默 97% ≤0.2s，
        # 0.5s 以上每分钟不足 1 次，不会误触发）。退避翻倍、上限 15s
        self._reroll_base = max(0.3, self._reroll_cycles * self.cycle_s)
        self._reroll_wait = self._reroll_base
        self._ff_log_t = 0.0
        self._sync_log_t = 0.0
        self.create_timer(0.001, self._tick_beacon_tdma)  # 1ms 精度检查

        self.get_logger().info(
            f'ir_tx 就绪 [Beacon TDMA]: id={self.drone_id} '
            f'周期={self.cycle_ms:.0f}ms 时槽偏移={self.my_slot_offset * 1000:.0f}ms '
            f'(slots={slots} × {slot_w}ms)（按 g 启动聚集后才开始发射）')

    # ---- 萤火虫相位对齐（多对端：逐个对端独立观测/修正）----
    def _firefly_sync(self):
        """扫描各对端的信标记录（50ms 节流），有新记录即修正本机周期锚点。

        对端 k 应在本机网格的第 k 时槽（k×slot_w）出现；观测相位与期望槽位
        之差 δ 分段增益修正（大误差大步长）。只扫 0..slots-1 的编号文件——
        信标 4bit ID 无校验和，误码帧解出的幻影编号天然落在文件范围之外。
        任意对端可见即复位聋区步进计时（掉电降级：少一个文件照常收敛）。
        """
        now_mono = time.monotonic()
        if now_mono - self._ff_scan_t < 0.05:
            return
        self._ff_scan_t = now_mono

        for pid in range(self._tdma_slots):
            if pid == self.drone_id:
                continue
            pt = peer_read(pid)
            if pt <= 0.0 or self._peer_last.get(pid) == pt:
                continue
            # 陈旧记录过滤：peer 文件是跨进程/跨运行的（重启后 monotonic 会
            # 重新计时），上一次运行残留的时间戳若晚于本机周期锚点，会让
            # 下面的"找周期锚点"循环一次都不执行、δ 变成 -86 秒这种荒谬值
            # （2026-11-25 实测：🦋 显示 δ=-86167ms）。超过 2 秒即丢弃。
            if now_mono - pt > 2.0:
                self._peer_last[pid] = pt      # 记为已处理，避免反复读同一陈旧值
                continue
            self._peer_last[pid] = pt
            self._peer_wall[pid] = now_mono
            self._last_peer_wall = now_mono
            self._reroll_wait = self._reroll_base

            s = self._cycle_start
            while s + self.cycle_s <= pt:            # 找到信标所在周期的锚点
                s += self.cycle_s
            delta = (pt - s) - pid * self.slot_w_s
            # 环形折叠：用取模保证 δ 落在 ±半周期内（旧写法只加减一个周期，
            # 遇到跨多周期的大偏差会残留巨大数值）
            delta = (delta + self.cycle_s * 0.5) % self.cycle_s - self.cycle_s * 0.5

            self._ff_deltas[pid] = delta
            self._last_delta_ms = delta * 1000.0
            # 分段增益：误差大→大步长快速拉回（聋区步进/漂移踢出的偏差），
            # 误差小→10% 细收敛防抖。仅折半边界 ±1ms 的环形模糊区丢弃本帧。
            # （旧版 >45ms 一律整帧拒绝——步进一旦把 δ 踢过界就永久卡死，
            #   表现为 peer=None 却显示锁定，2026-10-24 双机实测抓到）
            ad = abs(delta)
            gain = 0.0
            if ad <= self.cycle_s * 0.49:
                gain = 0.1 if ad < 0.015 else (0.3 if ad < 0.045 else 0.6)
                self._cycle_start += delta * gain
                # 只打印有意义的修正（>10ms：收敛/恢复事件），2s 节流；
                # 稳态锁定（δ~1ms）静默——细节看 10s 的 🦋 同步状态行
                # （注：曾因 print 缩进在节流外导致 δ=1ms 也逐帧刷屏，2026-11-03 修）
                if ad > 0.010 and now_mono - self._ff_log_t > 2.0:
                    self._ff_log_t = now_mono
                    print(f'[{time.strftime("%H:%M:%S")}] 🦋 相位修正 δ={delta * 1000:+.0f}ms '
                          f'(peer={pid})', flush=True)
            self._last_delta_peer_id = pid
            self._phase_total += 1
            self._phase_batch.append((pid, pt, now_mono, self._last_delta_ms, gain))

    # ---- NEC 定时回调 ----
    def _tick_nec(self):
        if not self.enabled:
            return
        if self.jitter > 0:
            time.sleep(random.uniform(0.0, self.jitter))

        # CSMA 避让：ir_rx 正在读帧（/dev/shm 忙标志）时推迟发射，
        # 避免本机载波踩坏进行中的接收（旧单线程系统天然避让，拆进程后丢失，此处找回）。
        # 最多等 180ms ≈ 最长一帧读期，超时则照发，保证发射节奏不塌。
        for _ in range(18):
            until = busy_until()
            now = time.monotonic()
            if now >= until:
                break
            time.sleep(min(0.01, max(0.001, until - now)))

        t0 = time.monotonic()
        # 预告窗：NEC 帧实际约 68ms，+7ms 留给 DDS 传输。
        # 原 0.12 高估 52ms，把 ir_rx 盲窗占空比推到 62%（4Hz×38%≈1.5 帧/s），
        # 修正窗在发送结束后按实际时长覆盖本窗。
        w = TxWindow()
        w.start = t0
        w.end = t0 + self.pre_window_s
        self.pub_window.publish(w)

        self.tx.send(self.address, self.command)

        # 修正窗
        w2 = TxWindow()
        w2.start = t0
        w2.end = time.monotonic()
        self.pub_window.publish(w2)
        self._stat_count += 1
        self._total_frames += 1
        self._stat(t0)

    # ---- Beacon TDMA 定时回调 ----
    def _tick_beacon_tdma(self):
        if not self.enabled:
            return
        self._firefly_sync()

        now = time.monotonic()

        # ---- 聋区自解：检测窗口随发射频率自适应，恢复动作为 ±30ms 定向步进 ----
        # 步进 30ms > 聋区宽 23ms，单侧断联一步保证跨出（检测 0.5s + 步进即时
        # ≈ 0.6s 恢复）；互盲时双方随机方向步进，1~2 步内错开。整周期随机
        # 重抽（旧方案）有 23% 概率落回聋区，步进没有。
        if (self._enable_t and now - self._enable_t > self._reroll_wait and
                (not self._last_peer_wall or now - self._last_peer_wall > self._reroll_wait)):
            waited = self._reroll_wait
            self._total_steps += 1
            self._cycle_start += 0.030 * random.choice((-1, 1))
            self._last_cycle_idx = -1
            self._fired_this_cycle = False
            self._enable_t = now
            self._reroll_wait = min(15.0, self._reroll_wait * 2)
            print(f"[{time.strftime('%H:%M:%S')}] 🎲 {waited / self.cycle_s:.0f} 个周期无同类信标，"
                  f"TDMA 相位步进 ±30ms（下次 {self._reroll_wait / self.cycle_s:.0f} 周期后）", flush=True)

        # ---- 10s 一次同步状态行（多对端：逐对端显示残差与数量）----
        if now - self._sync_log_t >= 10.0:
            self._sync_log_t = now
            live = [(pid, self._ff_deltas.get(pid, 0.0))
                    for pid, tw in sorted(self._peer_wall.items()) if now - tw < 2.0]
            if not live:
                state = '无同类'
            else:
                seg = ' '.join(f'{pid}:{d * 1000:+.1f}ms' for pid, d in live)
                tag = '锁定 ' if all(abs(d) < 0.003 for _, d in live) else '对齐中 '
                state = tag + seg
            print(f"[{time.strftime('%H:%M:%S')}] 🦋 TDMA id={self.drone_id} "
                  f"周期{self.cycle_ms:.0f}ms 槽{self.my_slot_offset * 1000:.0f}ms | "
                  f"{state} 对端{len(live)}台", flush=True)

        elapsed = now - self._cycle_start
        cycle_idx = int(elapsed // self.cycle_s)
        phase = elapsed - cycle_idx * self.cycle_s

        # 周期边界重置发射标志：用周期序号判断。
        # （原写法 phase < my_slot_offset 对 drone_id=0 永不成立——offset=0 时
        #   发射一帧后永久静默，双机实测：换编号后哑的永远是 0 号）
        if cycle_idx != self._last_cycle_idx:
            self._last_cycle_idx = cycle_idx
            self._fired_this_cycle = False

        # 检查是否进入自己的时槽（且本周期还没发过）
        if phase >= self.my_slot_offset and not self._fired_this_cycle:
            self._fired_this_cycle = True

            t0 = time.monotonic()
            # 预告窗
            w = TxWindow()
            w.start = t0
            w.end = t0 + 0.009  # 信标帧约 7.3ms（含校验位）+ DDS 余量
            self.pub_window.publish(w)

            send_beacon(self.tx, self.drone_id)

            # 修正窗
            w2 = TxWindow()
            w2.start = t0
            w2.end = time.monotonic()
            self.pub_window.publish(w2)
            self._stat_count += 1
            self._total_frames += 1
            self._stat(t0)

    def _publish_diag(self):
        """10 Hz 发布发射侧诊断：步进累计、相位残差、可见对端数。

        CSV 判读：steps 在增长而 rx 侧 n_peer=0 → 相位一直没对上（聋区自解在挣扎）；
        steps 不动、peers_visible=0 而 rx 侧有帧 → 萤火虫记录写入路径异常。
        """
        m = TxDiag()
        m.header.stamp = self.get_clock().now().to_msg()
        m.total_frames = int(self._total_frames)
        m.total_steps = int(self._total_steps)
        now = time.monotonic()
        m.peers_visible = int(sum(1 for t in self._peer_wall.values() if now - t < 2.0))             if hasattr(self, '_peer_wall') else 0
        m.last_delta_ms = float(self._last_delta_ms)
        m.cycle_ms = float(getattr(self, 'cycle_ms', 0.0))
        m.slots = int(getattr(self, '_tdma_slots', 0))
        m.last_delta_peer_id = self._last_delta_peer_id
        m.phase_start_s = self._phase_start_s
        m.phase_total = self._phase_total
        if self._phase_batch:
            ids, beacons, scans, deltas, gains = zip(*self._phase_batch)
            m.phase_peer_ids = list(ids)
            m.phase_beacon_s = list(beacons)
            m.phase_scan_s = list(scans)
            m.phase_delta_ms = list(deltas)
            m.phase_gain = list(gains)
        self.pub_diag.publish(m)
        self._phase_batch.clear()

    # ---- 统计输出 ----
    def _stat(self, t0):
        now = time.time()
        if now - self._last_stat >= 5.0:
            self._stat_count = 0
            self._last_stat = now

    # ---- 回调：聚集开关同时控制发射（按 g 开始、按 h 停止）----
    def _on_enable(self, msg):
        self.enabled = msg.data
        if msg.data and self.mode == 'beacon' and hasattr(self, '_cycle_start'):
            # 每次启用重抽 TDMA 相位——中了相位彩票按 h→g 即可，无需重启
            self._cycle_start = time.monotonic()
            self._last_cycle_idx = -1
            self._fired_this_cycle = False
            self._peer_last = {}
            self._peer_wall = {}
            self._last_peer_wall = 0.0
            self._enable_t = time.monotonic()
            self._phase_start_s = self._enable_t
            self._last_delta_peer_id = -1
            self._reroll_wait = self._reroll_base
        self.get_logger().info(f'发射随聚集模式 {"启用" if msg.data else "停用"}')

    def destroy_node(self):
        try:
            self.tx.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = IrTxNode()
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
