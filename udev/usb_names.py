#!/usr/bin/env python3
"""USB 序列裝置的固定名稱：/dev/<資料夾>/<名稱>（udev 的 symlink）。

    python3 usb_names.py [--dir 資料夾] [--records 紀錄的資料夾]         不帶指令：互動選單（下面的功能都在裡面）
    python3 usb_names.py ... scan                    列出現在插著的 USB 序列裝置
    python3 usb_names.py ... add /dev/ttyUSB0 imu    取名，接著安裝規則（會要 sudo）
                             [--by serial|port]      指定怎麼分辨（預設自動選）
    python3 usb_names.py ... list                    這台電腦的名稱，逐一檢查
    python3 usb_names.py ... remove imu              刪掉一個名稱，接著安裝規則
    python3 usb_names.py ... install                 照紀錄寫入 /etc/udev 的規則並套用
    python3 usb_names.py ... rules                   只印出規則，不安裝

--dir：名稱放在 /dev 底下哪個資料夾（預設 usb_names，也就是 /dev/usb_names/<名稱>），通常取機器人的名字。
--records：每台電腦的紀錄 <主機名稱>.json 放在哪個資料夾（預設 ~/.config/usb_names）；放進機器人的 repo
就能跟著 git 走。兩個都要每次給一樣的：選單裡設定的捷徑指令會記住它們。

第一次使用（以 IMU 為例）：
    1. scan 找到 IMU 是哪一個，例如 /dev/ttyUSB0。
    2. add /dev/ttyUSB0 imu，輸入 sudo 密碼。
    3. 看到 /dev/usb_names/imu -> ttyUSB0 就完成。拔掉再插回去，list 確認名稱還在。

為什麼要取名：Linux 照插入的順序編 ttyUSB*、ttyACM*，所以 ttyUSB0 可能換成別的裝置。udev 規則
會另外建一個跟著裝置走的名稱。

怎麼分辨裝置：
- 序號在現在插著的裝置裡是唯一的：用 VID:PID 加序號認，插哪個 USB 孔都可以。
- 沒有序號，或跟別的裝置重複：用插的 USB 孔認（udev 的 KERNELS，例如 1-4.4），名稱就跟著那個孔。
- 便宜的 USB 轉序列晶片常常序號都一樣（IMU 的 CP2102 是 0001），所以同款的裝置要全部插著再取名，
  工具才看得出序號重複。
- 一個裝置有好幾個序列埠時（例如 ToF 的 FT2232 有兩個，只有第一個有資料），名稱只指向取名時選的
  那一個：規則多比對它是第幾個 USB 介面（udev 的 ID_USB_INTERFACE_NUM）。
  CP210x（CP2101–CP2104）可以換一個自己的序號：選單 9（cp210x_serial.py），取名時選到序號重複的
  CP210x 也會問要不要先換；換了就能用序號認。

每台電腦各自取名，紀錄在 <紀錄的資料夾>/<主機名稱>.json：用 USB 孔認的名稱跟那台電腦的接法有關，
每台電腦各自命名插在自己身上的裝置。add、remove、install 會照這份紀錄寫
/etc/udev/rules.d/99-<資料夾>.rules（_ 換成 -，要 sudo）並重新載入 udev。container 掛著 /dev 時，
裡面也看得到這些名稱。這個資料夾是主機用的工具，不是 ROS 套件（沒有 package.xml，colcon 會略過）。
只用 Python 標準函式庫。用自己的帳號執行，不要加 sudo：只有安裝規則那一步
它會自己要 sudo。
"""
import argparse
import datetime
import glob
import json
import os
import re
import socket
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
NAME_RE = re.compile(r'^[a-z0-9][a-z0-9_]{0,31}$')
TTY_RE = re.compile(r'^tty(USB|ACM)\d+$')
SERIAL_RE = re.compile(r'^(?=.{1,126}$)[A-Za-z0-9._:+-]+( [A-Za-z0-9._:+-]+)*$')   # safe inside a udev rule's quotes
METHODS = ('serial', 'port')
DIR_RE = re.compile(r'^[a-z][a-z0-9_]{0,31}$')
DEFAULT_DIR, DEFAULT_RECORDS = 'usb_names', os.path.expanduser('~/.config/usb_names')
BASHRC = os.path.expanduser('~/.bashrc')


def configure(link_dir=DEFAULT_DIR, records=DEFAULT_RECORDS):
    """Where the names go (/dev/<link_dir>/<name>, its rules file, its alias block) and where the records are."""
    global LINK_DIR, RECORDS, RULES_PATH, ALIAS_BEGIN, ALIAS_END, ALIAS_RE
    if not DIR_RE.match(link_dir):
        raise UserError(f'--dir {link_dir!r}：小寫英文開頭，只能用小寫英文、數字和 _')
    LINK_DIR, RECORDS = link_dir, os.path.abspath(os.path.expanduser(records))
    RULES_PATH = f'/etc/udev/rules.d/99-{link_dir.replace("_", "-")}.rules'
    ALIAS_BEGIN, ALIAS_END = f'# >>> {link_dir} usb_names >>>', f'# <<< {link_dir} usb_names <<<'
    ALIAS_RE = re.compile(r'\n*' + re.escape(ALIAS_BEGIN) + r'.*?' + re.escape(ALIAS_END) + r'\n?', re.S)


class UserError(Exception):
    pass


configure()


# ------------------------------------------------------------------------------- devices --
def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def devices(sys_root='/sys'):
    """The USB serial devices plugged in now: [{tty, vid, pid, serial, port, interface, product}].
    `port` is the USB device's kernel name (udev's KERNELS: bus-port.port...); `interface` its USB
    interface the tty is on ('00', '01', ...: a device can have several serial ports)."""
    out = []
    for path in sorted(glob.glob(os.path.join(sys_root, 'class', 'tty', 'tty*'))):
        tty = os.path.basename(path)
        if not TTY_RE.match(tty):
            continue
        d = os.path.realpath(os.path.join(path, 'device'))
        interface = None
        while d != os.path.dirname(d) and not os.path.isfile(os.path.join(d, 'idVendor')):
            interface = interface or _read(os.path.join(d, 'bInterfaceNumber'))
            d = os.path.dirname(d)
        if not os.path.isfile(os.path.join(d, 'idVendor')):
            continue
        out.append({
            'tty': tty,
            'vid': _read(os.path.join(d, 'idVendor')),
            'pid': _read(os.path.join(d, 'idProduct')),
            'serial': _read(os.path.join(d, 'serial')),
            'port': os.path.basename(d),
            'interface': interface,
            'product': ' '.join(x for x in (_read(os.path.join(d, 'manufacturer')),
                                            _read(os.path.join(d, 'product'))) if x),
        })
    return out


def matches(record, device):
    if (record['vid'], record['pid']) != (device['vid'], device['pid']):
        return False
    if record.get('interface') and record['interface'] != device.get('interface'):
        return False
    if record['by'] == 'serial':
        return record['serial'] == device['serial']
    return record['port'] == device['port']


def choose(device, plugged, by=None):
    """How to tell `device` apart: 'serial' if it has a usable serial that no other plugged device
    of its VID:PID shares, else 'port'. -> (method, why)."""
    twins = [d for d in plugged if d['port'] != device['port'] and (d['vid'], d['pid'], d['serial'])
             == (device['vid'], device['pid'], device['serial'])]          # the same device's other ports aren't
    usable = bool(device['serial']) and bool(SERIAL_RE.match(device['serial']))
    if by == 'serial':
        if not usable:
            raise UserError(f'{device["tty"]} 沒有可用的序號，請用 --by port')
        if twins:
            raise UserError(f'{device["tty"]} 的序號 {device["serial"]} 跟 '
                            f'{", ".join(d["tty"] for d in twins)} 一樣，請用 --by port')
        return 'serial', '指定的'
    if by == 'port':
        return 'port', '指定的'
    if not usable:
        return 'port', '它沒有可用的序號'
    if twins:
        return 'port', f'{", ".join(d["tty"] for d in twins)} 的序號也是 {device["serial"]}'
    return 'serial', f'序號 {device["serial"]} 在插著的裝置裡是唯一的'


# ----------------------------------------------------------------------- records, rules --
def records_path(host=None):
    return os.path.join(RECORDS, f'{host or socket.gethostname()}.json')


def load(path):
    if not os.path.exists(path):
        return {}
    with open(path) as f:
        data = json.load(f)
    names = data.get('names', {})
    for name, r in names.items():
        if not NAME_RE.match(name) or r.get('by') not in METHODS:
            raise UserError(f'{path}：{name!r} 這一筆格式不對')
    return names


def save(path, names):
    data = {'host': os.path.splitext(os.path.basename(path))[0],
            'note': f'written by usb_names.py; /dev/{LINK_DIR}/<name> on this machine',
            'names': dict(sorted(names.items()))}
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(data, f, indent=2)
        f.write('\n')
    os.replace(tmp, path)


def rule(name, r):
    match = [f'ATTRS{{idVendor}}=="{r["vid"]}"', f'ATTRS{{idProduct}}=="{r["pid"]}"']
    if r['by'] == 'serial':
        match.append(f'ATTRS{{serial}}=="{r["serial"]}"')
    else:
        match.insert(0, f'KERNELS=="{r["port"]}"')
    if r.get('interface'):
        # Not ATTRS{bInterfaceNumber}: every ATTRS of a rule must match on one device, and the
        # interface is a level below the one with the serial. usb_id sets this for every tty.
        match.append(f'ENV{{ID_USB_INTERFACE_NUM}}=="{r["interface"]}"')
    return f'SUBSYSTEM=="tty", {", ".join(match)}, SYMLINK+="{LINK_DIR}/{name}"'


def rules_text(names, source):
    lines = [f'# /dev/{LINK_DIR}/<name> for USB serial devices.',
             f'# Written by {os.path.abspath(__file__)} from {source}; edit that file with the tool, not this.']
    for name, r in sorted(names.items()):
        what = f'serial {r["serial"]}' if r['by'] == 'serial' else f'USB port {r["port"]}'
        if r.get('interface'):
            what += f', interface {r["interface"]}'
        lines.append(f'# {name}: {r.get("product") or "?"}, {r["vid"]}:{r["pid"]}, by {what}')
        lines.append(rule(name, r))
    return '\n'.join(lines) + '\n'


def health(names, plugged):
    """{name: (matching devices, current link target or None)}."""
    out = {}
    for name, r in names.items():
        hits = [d['tty'] for d in plugged if matches(r, d)]
        link = os.path.join('/dev', LINK_DIR, name)
        target = os.path.basename(os.path.realpath(link)) if os.path.islink(link) else None
        out[name] = (hits, target)
    return out


# ------------------------------------------------------------------------------- install --
def run(cmd):
    print('  $ ' + ' '.join(cmd), flush=True)
    if subprocess.run(cmd).returncode != 0:
        raise UserError(f'失敗：{" ".join(cmd)}')


def install(names, source):
    text = rules_text(names, source)
    with tempfile.NamedTemporaryFile('w', suffix='.rules', delete=False) as f:
        f.write(text)
        tmp = f.name
    try:
        print(f'安裝 {RULES_PATH}（sudo）：', flush=True)
        run(['sudo', 'install', '-m', '0644', tmp, RULES_PATH])
        run(['sudo', 'udevadm', 'control', '--reload-rules'])
        run(['sudo', 'udevadm', 'trigger', '--subsystem-match=tty', '--action=add'])
    finally:
        os.unlink(tmp)
    run(['sudo', 'udevadm', 'settle', '--timeout=3'])
    deadline = time.time() + 3.0
    plugged = devices()
    want = [n for n, (hits, _) in health(names, plugged).items() if len(hits) == 1]
    while time.time() < deadline and not all(os.path.islink(f'/dev/{LINK_DIR}/{n}') for n in want):
        time.sleep(0.1)
    show(names, plugged)


def show(names, plugged):
    if not names:
        print('這台電腦還沒有名稱')
        return
    for name, (hits, target) in sorted(health(names, plugged).items()):
        r = names[name]
        what = f'序號 {r["serial"]}' if r['by'] == 'serial' else f'USB 孔 {r["port"]}'
        if r.get('interface'):
            what += f' 介面 {r["interface"]}'
        if len(hits) == 1 and target == hits[0]:
            state = f'-> {target}'
        elif len(hits) == 1:
            state = f'對到 {hits[0]}，但{"還沒有連結" if target is None else "連結指到 " + target}：請重新套用規則'
        elif not hits:
            state = '沒有插著' + ('（或換到別的 USB 孔了）' if r['by'] == 'port' else '')
        else:
            state = f'同時對到 {len(hits)} 個裝置（{", ".join(hits)}）：全部插著再重新取名'
        print(f'  /dev/{LINK_DIR}/{name:16s} {r["vid"]}:{r["pid"]}  用{what:16s} {state}')


# ------------------------------------------------------------------------------ actions --
def tty_of(arg, plugged):
    real = os.path.basename(os.path.realpath(arg)) if arg.startswith('/') else arg
    for d in plugged:
        if d['tty'] == real:
            return d
    raise UserError(f'{arg}：不是現在插著的 USB 序列裝置（用 scan 看）')


def check_new(names, name, device):
    if not NAME_RE.match(name):
        raise UserError(f'{name!r}：只能用小寫英文、數字和 _（最多 32 個字）')
    if name in names:
        raise UserError(f'{name} 已經有了，要先刪掉')
    for other, rec in names.items():
        if matches(rec, device):
            raise UserError(f'/dev/{device["tty"]} 已經叫 /dev/{LINK_DIR}/{other}')


def record_of(device, method, plugged=()):
    """The record for naming `device` (one of `plugged`); with its USB interface when the device has
    more than one serial port."""
    several = sum(1 for d in plugged if d['port'] == device['port']) > 1
    record = {'by': method, 'vid': device['vid'], 'pid': device['pid'],
              'serial': device['serial'] if method == 'serial' else None,
              'port': device['port'] if method == 'port' else None,
              'product': device['product'], 'added': datetime.date.today().isoformat()}
    if several and device.get('interface'):
        record['interface'] = device['interface']
    return record


def commit(path, names, do_install=True):
    """Install the rules for `names`, then record them: a failed sudo or udevadm leaves the record
    as it was."""
    if do_install:
        install(names, path)
    save(path, names)


def print_scan(names, plugged):
    links = {t: n for n, (_, t) in health(names, plugged).items() if t}
    if not plugged:
        print('沒有插著的 USB 序列裝置（ttyUSB*、ttyACM*）')
    for i, d in enumerate(plugged, 1):
        named = f'   /dev/{LINK_DIR}/{links[d["tty"]]}' if d['tty'] in links else ''
        several = sum(1 for x in plugged if x['port'] == d['port']) > 1
        where = d['port'] + (f' if {d["interface"]}' if several and d.get('interface') else '')
        print(f'  {i}. /dev/{d["tty"]:8s} {d["vid"]}:{d["pid"]}  serial {d["serial"] or "-":16s} '
              f'port {where:16s} {d["product"]}{named}')


def remove_rules():
    print(f'移除 {RULES_PATH}（sudo）：', flush=True)
    run(['sudo', 'rm', '-f', RULES_PATH])
    run(['sudo', 'udevadm', 'control', '--reload-rules'])
    run(['sudo', 'udevadm', 'trigger', '--subsystem-match=tty', '--action=add'])
    run(['sudo', 'udevadm', 'settle', '--timeout=3'])


# ------------------------------------------------------------------------- shortcut --
ALIAS_NAME_RE = re.compile(r'^[A-Za-z_][A-Za-z0-9_-]{0,31}$')


def current_alias():
    try:
        with open(BASHRC) as f:
            m = re.search(re.escape(ALIAS_BEGIN) + r"\nalias ([A-Za-z0-9_-]+)=", f.read())
    except OSError:
        return None
    return m.group(1) if m else None


def set_alias(name):
    if not ALIAS_NAME_RE.match(name):
        raise UserError(f'{name!r}：只能用英文、數字、_ 和 -')
    text = open(BASHRC).read() if os.path.exists(BASHRC) else ''
    text = ALIAS_RE.sub('\n', text).rstrip('\n')
    block = (f"{ALIAS_BEGIN}\nalias {name}='python3 {os.path.abspath(__file__)} --dir {LINK_DIR} "
             f"--records {RECORDS}'\n{ALIAS_END}\n")
    with open(BASHRC, 'w') as f:
        f.write((text + '\n\n' if text else '') + block)


def remove_alias():
    if not os.path.exists(BASHRC):
        return False
    text = open(BASHRC).read()
    new = ALIAS_RE.sub('\n', text)
    if new == text:
        return False
    with open(BASHRC, 'w') as f:
        f.write(new)
    return True


# ----------------------------------------------------------------------------- menu --
def cp210x():
    """cp210x_serial.py, next to this file: giving a CP210x adapter its own serial."""
    sys.path.insert(0, HERE)
    import cp210x_serial
    return cp210x_serial


def ask(prompt):
    try:
        return input(prompt).strip()
    except EOFError:
        print()
        raise KeyboardInterrupt


def yes(prompt):
    return ask(prompt + ' [y/N] ').lower() in ('y', 'yes')


def pick(prompt, count):
    while True:
        a = ask(f'{prompt} [1-{count}]（0 回上一層）：')
        if a.isdigit() and 0 <= int(a) <= count:
            return int(a)
        print('  請輸入列出的編號')


def menu(path):
    while True:
        names, plugged = load(path), devices()
        state = health(names, plugged)
        summary = ', '.join(f'{n} -> {t}' if t else f'{n}（沒有連結）' for n, (_, t) in sorted(state.items()))
        alias = current_alias()
        print(f'\n========== 感測器序列埠的固定名稱（/dev/{LINK_DIR}/）==========')
        print(f'這台電腦：{socket.gethostname()}，{len(names)} 個名稱' + (f'（{summary}）' if names else ''))
        print(f'捷徑指令：{alias or "沒有設定"}')
        print('  1. 幫裝置取名')
        print('  2. 列出所有名稱（含檢查）')
        print('  3. 刪掉一個名稱')
        print('  4. 重新套用規則（拔插後名稱不見時用）')
        print('  5. 列出現在插著的 USB 序列裝置')
        print('  6. 設定捷徑指令（之後打它就開這個選單）')
        print('  7. 移除捷徑指令')
        print('  8. 移除這台電腦的規則（/etc 裡的規則檔；紀錄檔另外問）')
        print('  9. 給 CP210x 轉接板換序號（序號重複時：換了就能用序號認，插哪個孔都行）')
        print('  0. 離開')
        choice = ask('請選 [0-9]：')
        try:
            if choice == '0':
                return
            elif choice == '1':
                menu_add(path, names, plugged)
            elif choice == '2':
                print(f'{path}:')
                show(names, plugged)
            elif choice == '3':
                menu_remove(path, names)
            elif choice == '4':
                install(names, path)
            elif choice == '5':
                print_scan(names, plugged)
            elif choice == '6':
                name = ask('捷徑指令的名稱（直接按 Enter 用 usbname）：') or 'usbname'
                set_alias(name)
                print(f'已加到 {BASHRC}。開一個新的終端機，或執行 source ~/.bashrc，之後打 {name} 就會開這個選單。')
            elif choice == '7':
                print('已移除。' if remove_alias() else '沒有設定捷徑指令。')
            elif choice == '8':
                if yes(f'要刪掉 {RULES_PATH}，/dev/{LINK_DIR}/ 底下的名稱會全部消失。確定？'):
                    remove_rules()
                    if os.path.exists(path) and yes(f'也要刪掉這台電腦的紀錄 {path}（在 git 裡）？'):
                        os.remove(path)
                        print('紀錄已刪掉。')
                    else:
                        print('紀錄保留，之後用 4 可以重新套用。')
            elif choice == '9':
                cp210x().menu()
            else:
                print('  請輸入 0-9')
        except UserError as e:
            print(f'  {e}')


def menu_add(path, names, plugged):
    if not plugged:
        print('沒有插著的 USB 序列裝置。')
        return
    print('現在插著的 USB 序列裝置：')
    print_scan(names, plugged)
    i = pick('選一個裝置', len(plugged))
    if i == 0:
        return
    d = plugged[i - 1]
    name = ask(f'名稱（會出現在 /dev/{LINK_DIR}/ 底下，例如 imu；直接按 Enter 取消）：')
    if not name:
        return
    check_new(names, name, d)
    method, why = choose(d, plugged)
    twins = [x['tty'] for x in plugged if x['port'] != d['port'] and x['serial'] and x['serial'] == d['serial']]
    if method == 'port' and twins and d['vid'] == '10c4' and \
            yes(f'序號 {d["serial"]} 跟 {", ".join(twins)} 重複。要先給它換一個自己的序號嗎？'
                '（只改序號，要 sudo；換了就能用序號認，插哪個孔都行）'):
        serial = ask('新序號（英文、數字、. 和 -，最多 32 個字，例如 LIDAR-T）：')
        tool = cp210x()
        try:
            if serial and tool.cmd_set(f'/dev/{d["tty"]}', serial, yes=False) == 0:
                plugged = devices()
                d = next(x for x in plugged if x['port'] == d['port'])
                method, why = choose(d, plugged)
        except tool.Refused as e:
            print(f'  {e}')
    what = f'VID:PID {d["vid"]}:{d["pid"]} 加序號 {d["serial"]}，插哪個 USB 孔都可以' if method == 'serial' \
        else f'USB 孔 {d["port"]} 加 VID:PID，之後要一直插在這個孔'
    print(f'用 {what}（{why}）。')
    if method == 'serial' and yes('要改用 USB 孔認嗎？（換孔之後要重新取名）'):
        method = 'port'
    if not yes(f'會寫入 {RULES_PATH}（要 sudo）。繼續？'):
        return
    new = dict(names)
    new[name] = record_of(d, method, plugged)
    commit(path, new)


def menu_remove(path, names):
    if not names:
        print('這台電腦還沒有名稱。')
        return
    order = sorted(names)
    for i, n in enumerate(order, 1):
        print(f'  {i}. /dev/{LINK_DIR}/{n}')
    i = pick('要刪掉哪一個', len(order))
    if i == 0 or not yes(f'刪掉 /dev/{LINK_DIR}/{order[i - 1]}？'):
        return
    new = {k: v for k, v in names.items() if k != order[i - 1]}
    commit(path, new)


# ---------------------------------------------------------------------------------- main --
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host', help='the machine whose names (default: this one)')
    ap.add_argument('--dir', default=DEFAULT_DIR, help=f'the folder in /dev the names go in (default {DEFAULT_DIR})')
    ap.add_argument('--records', default=DEFAULT_RECORDS,
                    help=f'the folder of each machine\'s <host>.json (default {DEFAULT_RECORDS})')
    sub = ap.add_subparsers(dest='cmd')
    sub.add_parser('scan')
    a = sub.add_parser('add')
    a.add_argument('device', help='/dev/ttyUSB0, ttyACM1, a /dev/serial/by-id link ...')
    a.add_argument('name', help='lower case, digits, _ (it becomes /dev/<dir>/<name>)')
    a.add_argument('--by', choices=METHODS)
    a.add_argument('--no-install', action='store_true', help='only record it')
    r = sub.add_parser('remove')
    r.add_argument('name')
    r.add_argument('--no-install', action='store_true')
    sub.add_parser('list')
    sub.add_parser('install')
    sub.add_parser('rules')
    args = ap.parse_args(argv)

    configure(args.dir, args.records)
    path = records_path(args.host)
    if args.cmd is None:
        return menu(path)
    names = load(path)
    plugged = devices()
    if args.cmd == 'scan':
        print_scan(names, plugged)
    elif args.cmd == 'add':
        d = tty_of(args.device, plugged)
        check_new(names, args.name, d)
        method, why = choose(d, plugged, args.by)
        print(f'/dev/{LINK_DIR}/{args.name}：/dev/{d["tty"]}（{d["product"]}），用{"序號" if method == "serial" else "USB 孔"}認：{why}'
              + ('' if method == 'serial' else f'；之後要一直插在 USB 孔 {d["port"]}'))
        commit(path, dict(names, **{args.name: record_of(d, method, plugged)}), not args.no_install)
    elif args.cmd == 'remove':
        if args.name not in names:
            raise UserError(f'{args.name}：這台電腦沒有這個名稱')
        commit(path, {k: v for k, v in names.items() if k != args.name}, not args.no_install)
    elif args.cmd == 'list':
        print(f'{path}:')
        show(names, plugged)
    elif args.cmd == 'install':
        install(names, path)
    elif args.cmd == 'rules':
        sys.stdout.write(rules_text(names, path))


if __name__ == '__main__':
    try:
        main()
    except UserError as e:
        print(f'usb_names: {e}', file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        print()
        sys.exit(130)
