#!/usr/bin/env python3
"""短信标协议（Short Beacon Protocol, SBP）—— 用于大规模集群 TDMA 通信。

帧格式（总长约 7.3ms，约为 NEC 帧的 1/9）：
  [头mark 2000μs][头space 750μs][4bit ID + 1bit 偶校验: mark 350μs + space 350/700μs][停止mark 350μs]

设计要点：
  - 4bit ID + 1bit 偶校验（ID 各位异或）→ 支持 16 架，奇数个位误码（多径拉长
    space 致 0→1 翻位的典型单 bit 误码）直接拒收，不再生成鬼影对端
  - 头mark 2000μs（原设计 1500μs）：接收线程 0.5~1ms 的检测延迟会把头部截短，
    解码按区间 [900, 2600]μs 接受，同时容忍近距强信号拉伸
  - 时序远短于 NEC（NEC 头mark 9000μs），两类解码器互不误判
  - 方向/距离信息由帧头 2ms 期间的 ADC 采样提供（约 9 个样本）
  - TDMA 时槽宽度必须 > 本机盲窗（guard+预告窗+余辉 ≈28ms）+ 读帧时长
    （帧 7.3ms + 空闲判定 3ms）。双机配置：2 槽 × 40ms、周期下限 100ms → 每架 10Hz
  - 兼容性：奇校验位在停止位前，旧固件（无校验版）与本版不互通，机群需同时升级

与 NEC 的共存：ir_rx 先尝试 NEC 解码，失败后尝试 beacon 解码。
beacon 帧的 address 固定为 0xB5AC，command = drone_id。
"""

import time

# ---- 短信标时序常量（单位: 微秒）----
BEACON_HEADER_MARK = 2000      # 头mark 发送时长
BEACON_HEADER_MARK_MIN = 900   # 头mark 解码下限（容忍检测延迟截短）
BEACON_HEADER_MARK_MAX = 2600  # 头mark 解码上限（容忍强信号拉伸）
BEACON_HEADER_SPACE = 750
BEACON_BIT_MARK = 350
BEACON_ZERO_SPACE = 350
BEACON_ONE_SPACE = 700
BEACON_STOP_MARK = 350
BEACON_TOLERANCE = 250         # 头space 解码容差

# 信标 magic address（ir_rx 用此值区分信标帧与 NEC 帧）
BEACON_ADDR = 0xB5AC

# TDMA 默认参数
DEFAULT_SLOT_WIDTH_MS = 40.0
DEFAULT_MIN_CYCLE_MS = 100.0


def delay_us(us):
    """忙等微秒延时（与 ir_hw.delay_us 相同）"""
    target = time.perf_counter_ns() + us * 1000
    while time.perf_counter_ns() < target:
        pass


def _in_range(value, target, tolerance):
    return abs(value - target) < tolerance


def _parity_bit(drone_id):
    """偶校验：4bit ID 各位异或。"""
    return (drone_id ^ (drone_id >> 1) ^ (drone_id >> 2) ^ (drone_id >> 3)) & 1


def send_beacon(tx, drone_id):
    """通过 NecTransmitter（sysfd 门控 38kHz 载波）发送一帧短信标。阻塞约 7.3ms。

    tx: ir_hw.NecTransmitter 实例
    drone_id: 0~15（4bit）
    """
    gate = tx.carrier
    # 引导码
    gate(True)
    delay_us(BEACON_HEADER_MARK)
    gate(False)
    delay_us(BEACON_HEADER_SPACE)

    # 4bit ID + 1bit 偶校验（LSB first，与 NEC 一致）
    payload = drone_id | (_parity_bit(drone_id) << 4)
    for i in range(5):
        bit = (payload >> i) & 1
        gate(True)
        delay_us(BEACON_BIT_MARK)
        gate(False)
        delay_us(BEACON_ONE_SPACE if bit else BEACON_ZERO_SPACE)

    # 停止位
    gate(True)
    delay_us(BEACON_STOP_MARK)
    gate(False)


def decode_beacon(pulses, tolerance=BEACON_TOLERANCE):
    """从脉冲序列中尝试解码短信标帧。

    pulses: [(电平, 时长μs), ...]（与 ir_hw.poll_frames 输出同构）
    返回 {'drone_id': int} 或 None（不是信标帧）
    """
    if not pulses or len(pulses) < 3:
        return None

    # 在脉冲序列中搜索信标引导码（头mark 区间 + 头space 容差）
    for i in range(len(pulses) - 1):
        mark_dur = pulses[i][1]
        space_dur = pulses[i + 1][1]

        if BEACON_HEADER_MARK_MIN <= mark_dur <= BEACON_HEADER_MARK_MAX and \
           _in_range(space_dur, BEACON_HEADER_SPACE, BEACON_TOLERANCE):
            return _decode_beacon_bits(pulses, i + 2)

    return None


def _decode_beacon_bits(pulses, start_idx):
    """解码 4bit ID + 1bit 偶校验（阈值法：space > 500μs 判 1，否则判 0）。

    校验失败返回 None（多径误码帧拒收，防止鬼影对端）。
    """
    bits = []
    idx = start_idx

    while len(bits) < 5 and idx < len(pulses) - 1:
        mark_dur = pulses[idx][1]
        space_dur = pulses[idx + 1][1]

        if not _in_range(mark_dur, BEACON_BIT_MARK, tolerance=200):
            break
        if space_dur > 500:
            bits.append(1)
        else:
            bits.append(0)
        idx += 2

    if len(bits) != 5:
        return None

    # 偶校验：奇数个位误码直接拒收
    if bits[4] != (bits[0] ^ bits[1] ^ bits[2] ^ bits[3]):
        return None

    # LSB first
    drone_id = sum(bits[i] << i for i in range(4))
    return {'drone_id': drone_id}


# ---- 单元测试（本机可运行，不需硬件）----
def build_beacon_pulses(drone_id):
    """生成信标帧的脉冲序列（用于单元测试，含校验位）"""
    pulses = [(0, BEACON_HEADER_MARK), (1, BEACON_HEADER_SPACE)]
    payload = drone_id | (_parity_bit(drone_id) << 4)
    for i in range(5):
        bit = (payload >> i) & 1
        pulses.append((0, BEACON_BIT_MARK))
        pulses.append((1, BEACON_ONE_SPACE if bit else BEACON_ZERO_SPACE))
    pulses.append((0, BEACON_STOP_MARK))
    return pulses


if __name__ == '__main__':
    # 简单自测：编码→解码往返
    import random
    random.seed(42)
    ok = 0
    total = 100
    for _ in range(total):
        tid = random.randint(0, 15)
        # 加 ±100μs 抖动
        jittered = [(lv, d + random.randint(-100, 100)) for lv, d in build_beacon_pulses(tid)]
        result = decode_beacon(jittered)
        if result and result['drone_id'] == tid:
            ok += 1
    print(f"信标编解码自测: {ok}/{total} 通过")

    # 单 bit 误码（多径拉长 space 致 0→1）必须被校验拒收
    bad = 0
    for tid in range(16):
        for flip_pos in range(5):
            pulses = build_beacon_pulses(tid)
            # 第 flip_pos 个数据位 = pulses[2 + flip_pos*2 + 1]（space 脉冲）
            sp = pulses[2 + flip_pos * 2 + 1]
            flipped = (1, BEACON_ZERO_SPACE if sp[1] == BEACON_ONE_SPACE else BEACON_ONE_SPACE)
            corrupted = pulses[:2 + flip_pos * 2 + 1] + [flipped] + pulses[2 + flip_pos * 2 + 2:]
            if decode_beacon(corrupted) is not None:
                bad += 1
    assert bad == 0, f"{bad} 个单 bit 误码帧未被校验拒收"
    print("单 bit 误码全部拒收（鬼影防线）: 通过")

    # 头部被接收检测延迟截短（如 1100μs）仍可解码
    pulses = build_beacon_pulses(7)
    pulses[0] = (0, 1100)
    r = decode_beacon(pulses)
    assert r == {'drone_id': 7}, f"截短头部解码失败: {r}"
    print("截短头部(1100μs)解码: 通过")

    # NEC 帧不应被误判为信标
    nec_pulses = [(0, 9000), (1, 4500)] + [(0, 562), (1, 1687)] * 16 + [(0, 562)]
    r = decode_beacon(nec_pulses)
    assert r is None, f"NEC 帧被误判为信标: {r}"
    print("NEC 帧不被误判为信标: 通过")

    # 信标帧不应被 NEC 解码器误判
    from ir_hw import decode_pulses
    r2 = decode_pulses(build_beacon_pulses(5))
    assert r2 is None, f"信标帧被误判为NEC: {r2}"
    print("信标帧不被误判为NEC: 通过")
