"""SSH 终端，用最佳努力的只读快照显示状态。按键仍交给 cmd_menu.run_command。"""
from collections import deque
import json
import math
import os
import re
import select
import shutil
import sys
import time
import unicodedata


class Monitor:
    """在聚集节点内采样。所有时间仅用于显示，禁止回写控制状态。"""

    def __init__(self):
        self.rx = self.tx = self.uwb = self.battery = -math.inf
        self.floor = []
        self.restart()

    def restart(self):
        self.peers = {}
        self.raw = []
        self.sender = None
        self.since = time.monotonic()

    def snapshot(self, n, wall, mono):
        beacon = n._banner_mode == 'beacon'
        r = n._diag_rx if mono - self.rx < 1.5 else None
        t = n._diag_tx if mono - self.tx < 1.5 else None
        u = n.uwb
        pos = [u[k] for k in ('x', 'y', 'z')] if u['valid'] and mono - self.uwb < 1.5 else None
        if pos and not all(isinstance(v, (int, float)) and math.isfinite(v) for v in pos):
            pos = None
        batt = n.batt if mono - self.battery < 2 and math.isfinite(n.batt) and n.batt > 0 else None
        fresh = n.enabled and n.last_peer_time is not None and 0 <= wall - n.last_peer_time <= n._peer_timeout
        s = n.stats
        errors = []
        if 0 < n.batt < n.batt_warn:
            errors.append(f'低压 {n.batt:.2f}V 请立即降落')
        if n.enabled and n._out_of_boundary():
            errors.append('边界告警')
        if not pos:
            errors.append('UWB无效/超时 边界不可靠')
        if not batt:
            errors.append('无电压遥测')
        if r is None:
            errors.append('RX无诊断')
        elif r.thread_age_ms > 1000:
            errors.append('RX线程超时')
        if beacon and not t:
            errors.append('TX无诊断')
        if not all((n.log_file, n.event_file, n.phase_file)):
            errors.append('日志不完整')
        record = getattr(n, '_run_info', {})
        peers = []
        if beacon and n.enabled:
            # 时槽是候选编号，未见过的槽可能本来就没有飞机。
            expected = set(range(min(t.slots, 16) if t and t.slots else 3)) - {n._banner_drone_id}
            for pid in sorted(expected | self.peers.keys()):
                pt, value = self.peers.get(pid, (None, None))
                age = mono - pt if pt is not None else None
                live = age is not None and 0 <= age <= n._peer_timeout and pid in n._peers
                phase = n._phase_latest.get(pid)
                delta = phase[1] if live and phase and 0 <= mono - phase[0] < 2 else None
                peers.append([pid, value if live else None, age, delta, pid in expected])
        mode = {'hover': '悬停测试', 'spin': '自旋测试'}.get(n._test_mode, '聚集')
        return json.dumps(dict(
            ts=mono, id=n._banner_drone_id, mode=mode if n.enabled else '待机',
            aircraft=getattr(n, '_aircraft', {}), release=record.get('software', {}).get('release'),
            record_alerts=record.get('warnings', ['无实验档案']), run=record.get('run_label'),
            seconds=int(max(0, wall - n.start_time)) if n.start_time else 0,
            beacon=beacon, action=s['action'], pos=pos, battery=batt, errors=errors,
            rate=sum(0 <= wall - stamp <= 1 for stamp in n._frame_times), count=n._decode_count,
            peers=peers, waiting=n.enabled and mono - self.since > n._peer_timeout,
            total=s['modulus'] if fresh else None, side=s['peer_dir'], deg=s['pred_angle'],
            raw=[int(v) for v in self.raw] if fresh and any(self.raw) else [],
            sender=self.sender if fresh else None, dirs=n.dirs,
            floor=[round(v) for v in self.floor],
            build=(record.get('software', {}).get('code_sha256') or '')[:8],
            rx=[round(100*r.blind_duty), r.queue_depth, round(r.thread_age_ms)] if r else [],
            tx=[t.total_frames, t.total_steps, t.peers_visible] if t else [],
            folder=os.path.basename(os.path.dirname(n.log_file.name)) if n.log_file else '-',
        ), ensure_ascii=False, allow_nan=False, separators=(',', ':'))


# ANSI 只由前台生成，过滤后台的颜色、光标控制符及进程编号。
ANSI = re.compile(r'\x1b\[[0-?]*[ -/]*[@-~]')
PREFIX = re.compile(r'^(?:\[[^]]*\]\s*)+')
KEYS = dict(a='解锁', d='上锁', t='起飞', l='降落', g='聚集', h='停聚集并悬停',
            q='退出并请求悬停', **{'1': '悬停测试', '2': '自旋测试', '0': '恢复聚集'})
COLORS = {'head': '1;96', 'title': '1;97;44', 'bad': '1;97;41', 'warn': '1;93', 'good': '1;92',
          'key': '1;97', 'dim': '37', 'normal': '0'}


def clip(text, width):
    """中英文按终端列宽截断，末列留空，避免自动折行。"""
    out = []
    for char in text:
        if not char.isprintable():
            continue
        width -= 2 if unicodedata.east_asian_width(char) in ('W', 'F') else 1
        if width < 0:
            break
        out.append(char)
    return ''.join(out)


class Panel:
    def __init__(self):
        self.data = None
        self.detail = False
        self.feedback = '等待输入'
        self.expected_mode = None
        self.events = deque(maxlen=6)
        self.report = ''
        self.fatal = ''
        self.buffer = ''
        self.floor = []
        self.rx_summary = None

    def accept(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict) and isinstance(data.get('ts'), (int, float)):
                self.data = data
                if data.get('floor'):
                    self.floor = data['floor']
        except (ValueError, TypeError):
            self.report = '终端快照解析失败'

    def read_launch(self, stream):
        # 每轮有上限，异常刷屏时也能响应键盘。
        lines = (self.buffer + stream.read(32768)).split('\n')
        self.buffer = lines.pop()[-4096:]
        for line in lines:
            line = ANSI.sub('', line).strip()
            if '底噪: CH0=' in line:
                values = re.search(r'底噪: CH0=(\d+) CH1=(\d+) CH2=(\d+) CH3=(\d+)', line)
                if values:
                    self.floor = list(map(int, values.groups()))
            if '盲窗' in line and '帧头' in line and '盲跳' in line:
                self.rx_summary = (time.monotonic(), line[line.index('帧头'):].split())
            critical = any(k in line for k in ('[ERROR]', '[FATAL]', 'process has died',
                                                'Traceback (most recent', 'Exception in thread'))
            if critical or '[WARN]' in line or '失败' in line:
                text = PREFIX.sub('', line).strip() or line
                if 'process has died' in text or 'Exception in thread' in text:
                    self.fatal = line.removeprefix('[ERROR]').strip()
                    continue
                if not self.events or self.events[-1][1] != text:
                    self.events.append(('bad' if critical else 'warn', text, time.monotonic()))

    def command(self, key, node):
        key = key.strip().lower()
        if not key:
            return True
        if key == 'v':
            self.detail = not self.detail
            return True
        if key not in KEYS:
            self.feedback = '无效输入，请输入一个命令后回车'
            return True
        keep = node.run_command(key)
        self.feedback = time.strftime('%H:%M:%S') + ' 已发布 ' + KEYS[key] + '，执行未确认'
        if key in ('1', '2'):
            self.expected_mode = (KEYS[key], time.monotonic())
        elif key in ('0', 'h', 'q'):
            self.expected_mode = None
        return keep

    def sensors(self, width, now):
        d = self.data or {}
        fresh = 0 <= now - d.get('ts', -math.inf) < 2
        raw = d.get('raw', []) if fresh else []
        dirs = d.get('dirs') or ['右', '后', '左', '前']
        def channels(values):
            return ' '.join(f'{name}{values[i] if len(values) == 4 else "--":>4}'
                            for i, name in enumerate(dirs[:4]))
        sat = any(v >= 1020 for v in raw)
        who = f"  ID{d['sender']}" if raw and d.get('sender') is not None else ''
        label = 'ADC! ' if sat and width < 42 else 'ADC  '
        return [('warn' if sat else 'head', label + channels(raw) + who +
                 (' 饱和' if sat and width >= 42 else '')),
                ('dim', '底噪 ' + channels(self.floor))]

    def status(self, width, now):
        d = self.data
        if not d:
            return [('head', 'IR  |  正在等待聚集节点'),
                    ('warn', '尚无状态，请检查节点和编译版本')]
        if not 0 <= now - d['ts'] < 2:
            return [('head', f"IR  #{d['id']}"),
                    ('bad', '!! 状态中断超过2s  请核查后台节点')]
        short = width < 60
        running = d['mode'] != '待机'
        proto = 'TDMA' if d['beacon'] else 'NEC'
        identity = d.get('aircraft', {})
        body = identity.get('aircraft_no', '?')
        title = (f" {body} ID{d['id']} {d['mode']} {d['seconds']}s" if short else
                 f" 机身 {body}  ID{d['id']}  |  {d['mode']}  {proto}  {d['seconds']}s")
        if running and d['beacon']:
            live = sum(p[1] is not None and p[4] for p in d['peers'])
            title += f"  收到 {live}/{sum(p[4] for p in d['peers'])}"
        for extra in (d.get('release'), time.strftime('%H:%M:%S') if width >= 80 else None):
            if extra and clip(title + '  ' + extra, width) == title + '  ' + extra:
                title += '  ' + extra
        rows = [('title', title + ' ' * min(width, 120))]
        alerts = list(d['errors'])
        if self.expected_mode:
            mode, at = self.expected_mode
            if now - at > 1 and d['mode'] != mode:
                alerts.insert(0, mode + '未生效')
        # 优先呈现告警，每行尽量合并同类项。
        line = ''
        for item in alerts:
            more = (line + '  |  ' if line else '!! ') + item
            if line and clip(more, width) != more:
                rows.append(('bad', line))
                line = '!! ' + item
            else:
                line = more
        if line:
            rows.append(('bad', line))
        if d.get('record_alerts'):
            rows.append(('warn', '! ' + ' / '.join(d['record_alerts'])))
        pos = ' '.join(f'{v:.2f}' for v in d['pos']) + ' m' if d['pos'] else '--'
        volts = f"{d['battery']:.2f}V" if d['battery'] else '--'
        if d['battery'] or d['pos']:
            rows.append(('normal', f'电池 {volts}   UWB {pos}'))
        if running:
            total = d['total']
            deg = d['deg']
            bearing = d['side'] + (f'{deg:.0f}°' if deg is not None else '')
            info = f"聚合模 {total:.0f}  {bearing}" if total is not None else '聚合模 --  无新帧'
            action = d['action']
            if total is None and action.startswith(('保持', '靠近', '远离', '搜寻')):
                action = '上次' + action
            rows.append(('warn' if alerts or total is None or '丢失' in action else 'good',
                         f'决策 {action}  |  {info}'))
            for pid, value, age, delta, expected in d['peers']:
                if value is not None:
                    suffix = f'相位 {delta:+.1f}ms' if delta is not None else '相位 --'
                    label = '对端' if expected else '异常ID'
                    item = f'{label} {pid}   模 {value:>4.0f}  距今{age*1000:>3.0f}ms  {suffix}'
                    rows.append(('normal' if expected else 'warn', ' '.join(item.split()) if short else item))
                elif age is not None:
                    rows.append(('warn', f'! 对端 {pid}   接收中断 {age:.1f}s'))
                elif expected:
                    rows.append(('warn' if d['waiting'] else 'dim', f'  对端 {pid}   尚未收到有效数据'))
            rx = f"接收 {d['rate']}/s  #{d['count']}"
            if d['tx']:
                rx += f"   步进 {d['tx'][1]}"
            if not short and d['rx']:
                rx += f"   盲窗 {d['rx'][0]}%"
            rows.append(('dim', rx))
        if self.detail:
            rows.append(('dim', f"{d.get('release') or '?'}  {d.get('build', '')}  红外板 {identity.get('board_version', '--')} "
                         f"{identity.get('emitter', '')}  板号 {identity.get('board_serial') or '--'}"))
            if d.get('run'):
                rows.append(('dim', '实验 ' + d['run']))
            if d['rx']:
                rows.append(('dim', '盲窗 {}%  队列 {}  线程 {}ms'.format(*d['rx'])))
            if self.rx_summary and now - self.rx_summary[0] < 15:
                fields = self.rx_summary[1]
                rows.append(('dim', '上期 ' + ' '.join(fields[:3])))
                rows.append(('dim', ' '.join(fields[3:])))
            if d['tx']:
                rows.append(('dim', '发射 {}  步进 {}  可见 {}'.format(*d['tx'])))
            rows.append(('dim', '日志 ' + d['folder']))
        return rows

    def render(self, cols, height, now, typed=''):
        width = max(1, cols - 1)
        try:
            body = self.status(width, now)
            sensors = self.sensors(width, now)
        except (KeyError, ValueError, TypeError, IndexError):
            body = [('bad', '!! 快照格式不匹配，请核对节点版本')]
            sensors = [('head', 'ADC  --'), ('dim', '底噪 --')]
        if self.fatal:
            body.insert(1, ('bad', '!! ' + self.fatal))
        if self.report:
            body.insert(1, ('warn', '! ' + self.report))
        for kind, text, ts in reversed(self.events):
            if self.detail or now - ts < 10:
                body.append((kind, ('记录 ' if self.detail else '! ') + text))
                if not self.detail:
                    break
        keys = [('key', 'a解锁 d上锁 t起飞 l降落 g聚集 h悬停'),
                ('key', '1悬停测试 2自旋测试 0回聚集 v详情 q退出')]
        if width >= 42:
            keys[1] = ('key', keys[1][1].replace('0回聚集', '0恢复聚集'))
        if width >= 80:
            keys = [('key', keys[0][1] + ' | ' + keys[1][1])]
        if self.detail:
            keys[-1] = ('key', keys[-1][1].replace('v详情', 'v简洁'))
        if height >= len(body) + len(sensors) + len(keys) + 3:
            keys.insert(0, ('dim', '-' * min(76, width)))
        feedback = self.feedback if width >= 48 else re.sub(r'^\d\d:\d\d:\d\d ', '', self.feedback)
        bottom = [('head', feedback), ('key', '命令 + 回车 > ' + typed)]
        if len(body) + len(sensors) + len(keys) + len(bottom) > height:
            keys = [('key', 'a d t l g h | 1 2 0 | v q')]
        room = height - len(keys) - len(bottom) - len(sensors)
        if len(body) > room:
            bottom[0] = ('warn', '窗口过小，部分内容隐藏，请放大')
            # 给两行读数留位。小窗口优先显示危险提示和模式。
            body.sort(key=lambda row: {'bad': 0, 'title': 1, 'warn': 2}.get(row[0], 3))
        body = body[:max(0, room)]
        body[1:1] = sensors
        rows = (body + keys + bottom)[-max(1, height):]
        return [(kind, clip(text, width)) for kind, text in rows]


def paint(rows, previous, color):
    """只重画有变化的行。窗口缩放时调用者传空列表，重新布局。"""
    chunks = [] if previous else ['\x1b[2J']
    for i in range(max(len(rows), len(previous))):
        if rows[i:i+1] == previous[i:i+1]:
            continue
        chunks.append(f'\x1b[{i+1};1H\x1b[2K')
        if i < len(rows):
            kind, text = rows[i]
            chunks.append(f'\x1b[{COLORS[kind]}m{text}\x1b[0m' if color else text)
    if chunks:
        sys.stdout.write(''.join(chunks))
        sys.stdout.flush()


def run_panel(node, ros, string_type, qos):
    import termios
    import tty

    panel = Panel()
    node.create_subscription(string_type, 'gather/console', panel.accept, qos)
    log = os.environ['IR_CONSOLE_LOG']
    pid = int(os.environ.get('IR_LAUNCH_PID', '0'))
    color = 'NO_COLOR' not in os.environ
    fd = sys.stdin.fileno()
    original = termios.tcgetattr(fd)
    previous, shape, typed = [], None, ''
    with open(log, encoding='utf-8', errors='replace') as stream:
        try:
            tty.setcbreak(fd)
            print('\x1b[?1049h\x1b[?25l', end='', flush=True)
            while ros.ok():
                ros.spin_once(node, timeout_sec=0.0)
                panel.read_launch(stream)
                if pid:
                    try:
                        os.kill(pid, 0)
                    except ProcessLookupError:
                        panel.fatal = 'launch 已退出，指令可能无法送达'
                        pid = 0
                size = shutil.get_terminal_size()
                rows = panel.render(*size, time.monotonic(), typed)
                paint(rows, previous if shape == size else [], color)
                previous, shape = rows, size
                if not select.select([fd], [], [], .1)[0]:
                    continue
                char = os.read(fd, 1)
                if char in (b'', b'\x04'):
                    break
                if char in (b'\n', b'\r'):
                    if not panel.command(typed, node):
                        break
                    typed = ''
                elif char in (b'\x7f', b'\b'):
                    typed = typed[:-1]
                elif char == b'\x15':
                    typed = ''
                elif char == b'\x0c':
                    previous = []
                elif len(typed) < 12:
                    typed += chr(char[0]) if 32 <= char[0] < 127 else '?'
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, original)
            print('\x1b[0m\x1b[?25h\x1b[?1049l', end='', flush=True)
    print(panel.feedback, ' | 后台日志', log, flush=True)
