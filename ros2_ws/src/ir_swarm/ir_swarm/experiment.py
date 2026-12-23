"""机身档案与单次实验快照。只在安装和日志初始化时读写，不进入控制循环。"""
from datetime import datetime, timezone
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import sys

PROFILE = Path.home() / '.config/ir_swarm/aircraft.json'
USUAL = {0: '122', 1: '123', 2: '100'}
STATUS_FILE = 'status.csv'


def utc():
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds')


def profile(raw):
    try:
        data = json.loads(raw)
        if (isinstance(data, dict) and isinstance(data.get('radio_id'), int)
                and isinstance(data.get('aircraft_no'), str)
                and re.fullmatch(r'[0-9]{1,8}', data['aircraft_no'])
                and all(isinstance(data.get(k), str) and data[k].strip()
                        for k in ('board_version', 'emitter'))):
            return data
    except (TypeError, ValueError):
        pass
    return {}


def register(pid, args, path=PROFILE):
    """由树莓派宿主机 set_drone.sh 调用。保留换机号前的登记，直到操作者明确重录。"""
    old = profile(path.read_text(encoding='utf8')) if path.is_file() else {}
    if not args and old.get('radio_id') == pid:
        print(f"沿用机身 {old['aircraft_no']}  ID {pid}  红外板 {old['board_version']}  "
              f"{old['emitter']}  板号 {old.get('board_serial') or '未登记'}")
        return
    # 只在首次登记时采用已确认的机队配置，已有板号或换板记录优先。
    source = 'manual'
    if not args and not path.exists() and pid in USUAL:
        args = [USUAL[pid], '0.2', 'X4']
        source = 'fleet_default'
        print('首次采用机队默认配置，请核对机身和实物。')
    if not args and sys.stdin.isatty():
        example = USUAL.get(pid, '122')
        print('首次登记或机号变化。请核对实物，换板后可重录。')
        args = input(f'输入机身号 板版本 发射器 [板号]，例如 {example} 0.2 X4，回车跳过 > ').split()
    if not args:
        print('注意：机身/硬件待核对。本次未更新本机档案。')
        return
    if not 3 <= len(args) <= 5:
        raise ValueError('需要 机身号 板版本 发射器 [板号] [备注]')
    body, version, emitter, serial, note = [*args, *([''] * (5-len(args)))]
    obj = dict(aircraft_no=body, radio_id=pid, board_version=version, emitter=emitter,
               board_serial=serial or None, note=note or None, registered_utc=utc(), source=source)
    raw = json.dumps(obj, ensure_ascii=False, indent=2)
    if not profile(raw) or len(raw) > 2048:
        raise ValueError('机身号应为数字，版本、发射器不能为空，登记内容应简短')
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix('.tmp')
    temp.write_text(raw + '\n', encoding='utf8')
    temp.replace(path)
    print(f'已登记 机身 {body}  ID {pid}  红外板 {version}  {emitter}  板号 {serial or "未登记"}')


def code_hash(files):
    # files 为相对路径 → SHA-256。机号、现场参数和 100 号机专用脚本另行记录。
    selected = {k: v for k, v in files.items()
                if k in ('set_drone.sh', 'start_gather_docker.sh', 'ir_pwm_setup.sh')
                or (k.startswith('src/') and k.endswith(('.py', '.sh', '.msg', '.xml', '.cfg', 'CMakeLists.txt')))}
    return sha256(json.dumps(selected, sort_keys=True).encode()).hexdigest()


def software(ws, warnings):
    result = {'release': None, 'code_sha256': None}
    try:
        files = [ws/k for k in ('set_drone.sh', 'start_gather_docker.sh', 'ir_pwm_setup.sh')]
        files += [p for p in (ws/'src').rglob('*') if p.is_file() and
                  p.name.endswith(('.py', '.sh', '.msg', '.xml', '.cfg', 'CMakeLists.txt'))
                  and not set(p.parts).intersection({'.git', '__pycache__', '.pytest_cache', '.venv'})]
        hashes = {p.relative_to(ws).as_posix(): sha256(p.read_bytes()).hexdigest() for p in files}
        result['code_sha256'] = code_hash(hashes)
        manifest = json.loads((ws/'src/ir_swarm/config/release.json').read_text(encoding='utf8'))
        result['release'] = str(manifest['release'])
        for key in ('released_at', 'summary', 'previous_release'):
            if key in manifest:
                result[key] = manifest[key]
        result['matches_release'] = result['code_sha256'] == manifest['code_sha256']
        if not result['matches_release']:
            warnings.append('源码与发行版不符')
        # symlink-install 也可能残留旧的 Python 安装副本。
        package = Path(__file__).resolve().parent
        for f in ('nodes/gather_behavior.py', 'nodes/ir_tx_node.py', 'nodes/ir_rx_node.py',
                  'nodes/cmd_menu.py', 'nodes/uwb_reader.py', 'drivers/uwb.py',
                  'nodes/mavlink_bridge.py', 'drivers/datalink.py',
                  'experiment.py', 'console.py'):
            if sha256((package/f).read_bytes()).hexdigest() != hashes['src/ir_swarm/ir_swarm/'+f]:
                warnings.append('安装副本不一致 ' + f)
        fix = ws/'fix_100_local.sh'
        if fix.is_file():
            result['local_fix_sha256'] = sha256(fix.read_bytes()).hexdigest()
    except (OSError, ValueError, KeyError, TypeError):
        warnings.append('版本核验不完整')
    return result


def write_record(node, base, identity, ws=None, params_path=None):
    """记录 launch 实际选取的 YAML，并单独读取决策节点已解析的参数（含默认值）。"""
    ws = Path(ws or os.environ.get('IR_WORKSPACE', '/workspace'))
    pid = node._banner_drone_id
    warnings = []
    if not identity:
        warnings.append('硬件未登记')
    elif identity['radio_id'] != pid:
        warnings.append('档案与通信ID不符')
    record = dict(schema=1, recorded_utc=utc(), directory=base.name, status_file=STATUS_FILE,
                  run_label=os.environ.get('IR_RUN', '').strip() or None,
                  receiver_id=pid, protocol=node._banner_mode, aircraft=identity or None,
                  software=software(ws, warnings), warnings=warnings,
                  control={}, params_sha256=None, console_log=os.environ.get('IR_CONSOLE_LOG'))
    try:
        for key in node.list_parameters([], 0).names:
            if key not in ('use_sim_time', 'start_type_description_service') and '.' not in key:
                val = node.get_parameter(key).value
                record['control'][key] = val.tolist() if hasattr(val, 'tolist') else val
    except Exception as exc:
        warnings.append('控制参数读取不完整 ' + type(exc).__name__)
    try:
        if params_path is None:
            from ament_index_python.packages import get_package_share_directory
            params_path = Path(get_package_share_directory('ir_swarm'))/'config/params.yaml'
        data = params_path.read_bytes()
        (base/'params.yaml').write_bytes(data)
        record['params_sha256'] = sha256(data).hexdigest()
        import yaml
        cfg = yaml.safe_load(data)
        for section in ('ir_tx', 'gather_behavior'):
            values = cfg[section]['ros__parameters']
            if values['drone_id'] != pid or values['mode'] != node._banner_mode:
                warnings.append(section + ' 身份或模式不符')
        if identity.get('aircraft_no') == '100' and cfg['mavlink_bridge']['ros__parameters']['port'] != '/dev/ttyAMA2':
            warnings.append('请核对100号机串口')
    except Exception as exc:
        warnings.append('配置快照或校验失败 ' + type(exc).__name__)
    raw = json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False)
    temp = base/'experiment.json.tmp'
    temp.write_text(raw + '\n', encoding='utf8')
    temp.replace(base/'experiment.json')
    return record


if __name__ == '__main__':
    register(int(sys.argv[1]), sys.argv[2:])
