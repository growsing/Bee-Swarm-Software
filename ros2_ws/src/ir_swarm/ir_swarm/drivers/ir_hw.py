#!/usr/bin/env python3
"""红外硬件层 —— 时序常量与 NEC 编解码移植自 gather.py，接收改为独立线程轮询。

与原版的关键差异（这正是本次迁移要解决的问题）：
  原版 read_frame() 的忙轮询与发射串在同一个主循环里，收发互相阻塞；
  现版 IrReceiver 在独立线程里轮询——空闲期轻量轮询（0.5ms 间隔）等帧头，
  进帧后忙轮询记录边沿（时序方法与原版 read_frame 一致）——接收与发射
  （另一进程的 ir_tx）完全并行。

为什么不用 lgpio 告警回调（本想用的更优雅方案）：
  首机实测 Ubuntu 6.8 raspi 内核上 lgpio.callback 一个边沿都不触发
  （电平轮询正常、回调边沿数=0），告警机制不可用，故退回轮询线程。

发射 NecTransmitter 保持原版忙等时序不变（delay_us 忙等是刻意的，
Linux 非实时系统下这是保证 562/1687us 位时序最可靠的方式），
配合 ir_tx 独立节点/进程独占 CPU 核使用。
"""

import threading
import time
from collections import deque

# ---- NEC 时序常量（与 gather.py 完全一致，单位: 微秒）----
NEC_HEADER_MARK = 9000
NEC_HEADER_SPACE = 4500
NEC_BIT_MARK = 562
NEC_ZERO_SPACE = 562
NEC_ONE_SPACE = 1687
NEC_REPEAT_SPACE = 2250
IDLE_TIMEOUT_US = 120000          # 帧空闲判定：边沿间隔超过该值即认为一帧结束


def delay_us(us):
    """忙等微秒延时（与原版一致，勿改成 sleep——精度不够）。"""
    target = time.perf_counter_ns() + us * 1000
    while time.perf_counter_ns() < target:
        pass


# ---- 接收忙标志（跨进程 CSMA：ir_rx 写，ir_tx 读）----
# 旧单线程 gather.py 天然"读完帧再发射"；拆成独立进程后发射定时器会在
# 接收线程读帧途中开火，本机 38kHz 载波把进行中的帧踩成残帧（实测约
# 四分之一同类帧损失于此）。用 DDS 话题做避让会被单线程执行器阻塞而
# 失效，故用 /dev/shm 文件：无额外线程、无 GIL 干扰，读写均 <0.1ms。
BUSY_FILE = '/dev/shm/ir_swarm_rx_busy'


def busy_write(until_monotonic):
    """接收线程锁帧时声明"忙到 until（time.monotonic 秒）"。"""
    try:
        with open(BUSY_FILE, 'w') as f:
            f.write(f'{until_monotonic:.6f}')
    except Exception:
        pass


def busy_until():
    """发射侧读取当前忙截止时刻；无文件/内容异常返回 0（不避让）。"""
    try:
        with open(BUSY_FILE) as f:
            return float(f.read() or 0.0)
    except Exception:
        return 0.0


# ---- 同类信标记录（跨进程萤火虫相位同步：ir_rx 写，ir_tx 读）----
# 未同步的 TDMA 会被各机时钟漂移拖着相位缓慢滑动，周期性扫进对方发射后的
# 聋区——表现为运行十几分钟断链几分钟、重启又好。同步机制：ir_rx 把每个
# 同类信标的到达时刻写文件（每对端独立文件，多机互不覆盖），ir_tx 据此
# 把自己的周期锚点向"各对端在其时槽上出现"对齐，锁定后相位恒定。
PEER_FILE_BASE = '/dev/shm/ir_swarm_peer_beacon'   # 实际文件：<base>_<对端编号>


def peer_write(peer_id, mono_time):
    """ir_rx：记录刚解出的同类信标到达时刻（对端编号即文件名）。"""
    try:
        with open(f'{PEER_FILE_BASE}_{int(peer_id)}', 'w') as f:
            f.write(f'{mono_time:.6f}')
    except Exception:
        pass


def peer_read(peer_id):
    """ir_tx：读指定对端的最新信标时刻；无文件/异常返回 0.0。"""
    try:
        with open(f'{PEER_FILE_BASE}_{int(peer_id)}') as f:
            return float(f.read() or 0.0)
    except Exception:
        return 0.0


# ═══════════════════════════════════════════════════════════════════════
# 发射
# ═══════════════════════════════════════════════════════════════════════

class NecTransmitter:
    """38kHz 载波由硬件 PWM 产生，NEC 位时序由预打开 sysfs 门控。

    关键优化（Ubuntu 实测修复 93% 帧丢失）：
      rpi_hardware_pwm 库的 pwm.start()/stop() 每次做 open()+write()+close()，
      偶发 3.9ms 内核延迟 → NEC 时序被拉长 → 接收端解码失败。
      预打开 enable 文件描述符 + 预分配字节 → 实测最大仅 11.9μs。
    """

    def __init__(self, pwm_channel=0, pwm_chip=0, pwm_freq=38000, duty=50):
        import os
        self._os = os
        base = f'/sys/class/pwm/pwmchip{pwm_chip}/pwm{pwm_channel}'
        period_ns = int(1e9 / pwm_freq)
        duty_ns = int(period_ns * duty / 100)

        # 一次性配置
        if not os.path.exists(f'{base}/enable'):
            with open(f'/sys/class/pwm/pwmchip{pwm_chip}/export', 'w') as f:
                f.write(str(pwm_channel))
            import time as _t; _t.sleep(0.1)
        with open(f'{base}/period', 'w') as f:
            f.write(str(period_ns))
        with open(f'{base}/duty_cycle', 'w') as f:
            f.write(str(duty_ns))

        # 预打开 + 预分配（核心优化）
        self._enable_fd = os.open(f'{base}/enable', os.O_WRONLY)
        self._B1 = b'1'
        self._B0 = b'0'
        os.write(self._enable_fd, self._B0)  # 初始关断

    def send(self, address, command):
        """发送一帧标准 NEC（地址+反码+命令+反码，LSB first），阻塞约 68ms。"""
        fd = self._enable_fd
        B1, B0 = self._B1, self._B0
        w = self._os.write

        # 引导码
        w(fd, B1); delay_us(NEC_HEADER_MARK); w(fd, B0)
        delay_us(NEC_HEADER_SPACE)

        # 32bit 数据（LSB first）
        data_bytes = [
            address & 0xFF,
            (~address) & 0xFF,
            command & 0xFF,
            (~command) & 0xFF,
        ]
        for byte in data_bytes:
            for i in range(8):
                bit = (byte >> i) & 1
                w(fd, B1); delay_us(NEC_BIT_MARK); w(fd, B0)
                delay_us(NEC_ONE_SPACE if bit else NEC_ZERO_SPACE)

        # 停止位
        w(fd, B1); delay_us(NEC_BIT_MARK); w(fd, B0)

    def carrier(self, on):
        """门控 38kHz 载波输出（信标短帧用；NEC 帧走 send() 的内联快路径）。"""
        self._os.write(self._enable_fd, self._B1 if on else self._B0)

    def close(self):
        try:
            self._os.write(self._enable_fd, self._B0)
            self._os.close(self._enable_fd)
        except Exception:
            pass


# ═══════════════════════════════════════════════════════════════════════
# 解码（移植自 gather.py decode_pulses / decode_data_bits，阈值一致）
# ═══════════════════════════════════════════════════════════════════════

def _in_range(value, target, tolerance):
    return abs(value - target) < tolerance


def decode_pulses(pulses, tolerance=400.0):
    """在脉冲序列中找 NEC 引导码并解码。pulses 为 [(电平, 时长us), ...]。

    注意: 帧长保护为 <3（重复码帧只有 3 个脉冲：引导码 mark/space + 停止位）。
    原版 gather.py 此处写的是 <4，导致重复码分支永远走不到（死代码），本版修正。
    """
    if not pulses or len(pulses) < 3:
        return None
    for i in range(len(pulses) - 1):
        mark_dur = pulses[i][1]
        space_dur = pulses[i + 1][1]
        if _in_range(mark_dur, NEC_HEADER_MARK, tolerance):
            if _in_range(space_dur, NEC_HEADER_SPACE, tolerance):
                return decode_data_bits(pulses, i + 2)
            if _in_range(space_dur, NEC_REPEAT_SPACE, tolerance):
                return {'repeat': True, 'valid': True, 'address': None, 'command': None}
    return None


def decode_data_bits(pulses, start_idx):
    """阈值法解码 32 位数据（容错结论来自实验：>1000us 判 1，>200us 判 0，mark<200 为噪声）。"""
    bits = []
    idx = start_idx
    while len(bits) < 32 and idx < len(pulses) - 1:
        mark_dur = pulses[idx][1]
        space_dur = pulses[idx + 1][1]
        if mark_dur < 200:
            break
        if space_dur > 1000:
            bits.append(1)
        elif space_dur > 200:
            bits.append(0)
        else:
            break
        idx += 2

    if len(bits) != 32:
        return {'valid': False, 'error': f'仅收到 {len(bits)} 位', 'address': None, 'command': None}

    # NEC 为 LSB first：bits[0] 是最低位（原版曾因 MSB 误解码出错，此处保持正确写法）
    address = sum(bits[i] << i for i in range(8))
    address_inv = sum(bits[i + 8] << i for i in range(8))
    command = sum(bits[i + 16] << i for i in range(8))
    command_inv = sum(bits[i + 24] << i for i in range(8))
    valid = ((address ^ address_inv) == 0xFF) and ((command ^ command_inv) == 0xFF)
    return {'address': address, 'command': command, 'valid': valid, 'repeat': False}


# ═══════════════════════════════════════════════════════════════════════
# 接收（事件驱动）
# ═══════════════════════════════════════════════════════════════════════

class IrReceiver:
    """TSOP34438 接收 + MCP3008 四通道 ADC。

    专用线程轮询：空闲期每 0.5ms 读一次电平等帧头（引导码 mark 9ms，足够捕获），
    检测到低电平后忙轮询整帧（边沿时序方法移植自 gather.py read_frame()，
    在旧系统上实测可解码）。完成的帧进入队列，节点定时 poll_frames() 取走解码。
    """

    def __init__(self, chip=4, ir_gpio=22, spi_bus=0, spi_device=0,
                 spi_speed=1000000, idle_timeout_us=IDLE_TIMEOUT_US,
                 idle_poll_period=0.0005, skip_cb=None, frame_start_cb=None):
        import lgpio     # 延迟导入
        import spidev
        self.lgpio = lgpio
        self.idle_timeout_us = idle_timeout_us
        self._ir_gpio = ir_gpio
        self._idle_poll_period = idle_poll_period
        self._skip_cb = skip_cb   # 返回 True 时跳过读帧（节点用于跳过自家回波，把线程让给真同类帧）
        self._frame_start_cb = frame_start_cb  # 锁住一帧开始读时回调（节点写 /dev/shm 忙标志供发射避让）

        # GPIO：输入 + 上拉（与原版 gather.py claim_input 一致）
        self.handle = lgpio.gpiochip_open(chip)
        try:
            lgpio.gpio_claim_input(self.handle, ir_gpio, lgpio.SET_PULL_UP)
        except AttributeError:
            try:
                lgpio.gpio_claim_input(self.handle, ir_gpio, lgpio.SET_BIAS_PULL_UP)
            except AttributeError:
                lgpio.gpio_claim_input(self.handle, ir_gpio)

        # ADC：MCP3008，四通道
        self.adc = spidev.SpiDev()
        self.adc.open(spi_bus, spi_device)
        self.adc.max_speed_hz = spi_speed
        self.adc.mode = 0

        self._frames = deque()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        # ---- 诊断计数（供节点发布 IrDiag，定位断联原因）----
        self._hdr_count = 0       # 帧头检测累计（含盲窗内被跳过的）
        self._skip_count = 0      # 盲窗跳过累计
        self._read_count = 0      # 实际进入读帧累计
        self._loop_beat = time.monotonic()   # 线程最近心跳（判断是否卡死）
        self._thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._thread.start()

    # ---- 接收线程 ----
    def _poll_loop(self):
        gpio = self._ir_gpio
        lg = self.lgpio
        while not self._stop.is_set():
            self._loop_beat = time.monotonic()
            try:
                if lg.gpio_read(self.handle, gpio) == 0:   # 帧头（引导码 mark，低电平）
                    self._hdr_count += 1
                    if self._skip_cb is not None and self._skip_cb():
                        self._skip_count += 1
                        time.sleep(0.002)
                        continue
                    self._read_count += 1
                    if self._frame_start_cb is not None:
                        try:
                            self._frame_start_cb()
                        except Exception:
                            pass
                    frame = self._read_frame()
                    if frame['pulses']:
                        with self._lock:
                            self._frames.append(frame)
                else:
                    time.sleep(self._idle_poll_period)
            except Exception:
                time.sleep(0.05)

    def _read_frame(self):
        """忙轮询一帧直到空闲超时，同时穿插 ADC 采样（与旧 gather.py 一致）。

        ADC 采样在帧头 9ms 引导码期间进行（每 200μs 一次，与旧系统相同），
        确保采到对方发射时的真实信号强度。采样和 GPIO 读取在同一线程内
        交替执行，没有 GIL 竞争，时序精度与旧系统一致。

        返回 {'pulses': [(电平, 时长us)], 'samples': [[ch0,ch1,ch2,ch3],...],
              'span_s': float, 'mono_start': float, 'mono_end': float}
        """
        gpio = self._ir_gpio
        lg = self.lgpio
        pulses = []
        samples = []
        last_state = 0
        first_time = last_time = time.time_ns() // 1000
        mono_start = time.monotonic()
        mono_end = mono_start
        last_sample_ns = time.time_ns()
        sample_interval_ns = 200000  # 200μs（与旧 gather.py 一致）

        while True:
            now = time.time_ns() // 1000
            if (now - last_time) > self.idle_timeout_us:
                break
            current_state = lg.gpio_read(self.handle, gpio)
            if current_state != last_state:
                pulses.append((last_state, now - last_time))
                last_state = current_state
                last_time = now
                mono_end = time.monotonic()

            # ADC 采样：仅在帧头期间（pulses 尚为空，对方正在发射引导码）
            if len(pulses) == 0 and current_state == 0:
                now_ns = time.time_ns()
                if (now_ns - last_sample_ns) >= sample_interval_ns:
                    try:
                        samples.append(self.read_adc_all())
                    except Exception:
                        pass
                    last_sample_ns = now_ns

        return {'pulses': pulses, 'samples': samples,
                'span_s': (last_time - first_time) / 1e6,
                'mono_start': mono_start, 'mono_end': mono_end}

    # ---- 对外接口（与旧版一致，节点代码无需改动）----
    def read_adc_all(self):
        """读取四通道 ADC 原始值（0~1023），移植自 gather.py adc_read_all()。"""
        vals = []
        for ch in range(4):
            resp = self.adc.xfer2([1, (8 + ch) << 4, 0])
            vals.append(((resp[1] & 3) << 8) + resp[2])
        return vals

    def poll_frames(self):
        """取走已完成待解码的帧。返回 [{'pulses': [...], 'span_s': float}, ...]，
        pulses 元素为 (前电平, 时长us)，直接喂给 decode_pulses()。"""
        with self._lock:
            frames = list(self._frames)
            self._frames.clear()
        return frames

    def diag_snapshot(self):
        """诊断快照（累计值 + 瞬时状态），供 IrDiag 发布。

        返回 dict:
          hdr / skip / read : 帧头检测 / 盲窗跳过 / 实际读帧 的累计数
          queue             : 当前待解码队列深度（持续增长=解码跟不上或线程异常）
          beat_age_ms       : 接收线程最近活动距今 ms（>1000 说明线程卡死）
        """
        with self._lock:
            q = len(self._frames)
        return {
            'hdr': self._hdr_count,
            'skip': self._skip_count,
            'read': self._read_count,
            'queue': q,
            'beat_age_ms': (time.monotonic() - self._loop_beat) * 1000.0,
        }

    def close(self):
        self._stop.set()
        self._thread.join(timeout=0.3)
        try:
            self.lgpio.gpio_free(self.handle, self._ir_gpio)
        except Exception:
            pass
        try:
            self.lgpio.gpiochip_close(self.handle)
        except Exception:
            pass
        try:
            self.adc.close()
        except Exception:
            pass
