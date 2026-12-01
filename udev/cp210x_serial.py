#!/usr/bin/env python3
"""給 CP210x USB 轉序列晶片換一個序號，讓同款的轉接板可以用序號分辨（usb_names.py），插哪個孔都行。

    python3 cp210x_serial.py                          互動選單：選一個、輸入新序號
    python3 cp210x_serial.py list                     列出插著的 CP210x
    python3 cp210x_serial.py set /dev/ttyUSB0 LIDAR-T  寫入新序號（會要 sudo）

usb_names.py 的選單也能進來（9），取名時選到序號重複的 CP210x 也會問要不要先換。

便宜的 CP2102 轉接板序號常常都是 0001（常見的 IMU、LiDAR 轉接板就是），usb_names.py 只能改用 USB 孔分辨，
換孔就要重新命名。序號存在晶片自己的設定記憶體，寫一次就會一直留著。

只改序號：VID、PID、產品名稱都不動，所以 Linux 的 cp210x 驅動照樣認得，IMU、LiDAR 本身也不受影響。
寫入前會讀晶片型號和鎖定狀態，只對 CP2101–CP2104、沒有鎖定的晶片寫（CP2102N 等的設定方式不同，不支援）。
寫完讓晶片重新連線，確認新序號真的留下來；仿製的晶片可能寫不進去，這時會說。

新序號：英文、數字、. 和 -，最多 32 個字，跟插著的其他 CP210x 不同。寫完要用 usb_names.py 重新命名：
原本用序號 0001 認的名稱（例如 imu）要先刪掉再取，否則它不會再對到這個晶片。

需要 pyusb（python3 -m pip install pyusb）和 libusb；寫入要 root，工具會自己用 sudo 重新執行寫入那一步。
CP210x 的設定請求照 Silicon Labs AN721：vendor 請求 0xFF，wValue 0x3704 序號、0x3708 重新連線、
0x370A 鎖定狀態、0x370B 晶片型號。
"""
import argparse
import glob
import os
import re
import subprocess
import sys
import time

VID = 0x10C4
SERIAL_RE = re.compile(r'^[A-Za-z0-9.-]{1,32}$')
CONFIG = 0xFF                    # vendor request for the configuration registers
REG_SERIAL, REG_RESET, REG_LOCK, REG_PART = 0x3704, 0x3708, 0x370A, 0x370B
PARTS = {0x01: 'CP2101', 0x02: 'CP2102', 0x03: 'CP2103', 0x04: 'CP2104'}   # the ones 0x3704 works on
OUT, IN = 0x40, 0xC0             # vendor request to the device, host-to-device / device-to-host


class Refused(Exception):
    pass


def read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def chips(sys_root='/sys'):
    """Every CP210x serial port plugged in: tty, USB port, bus/device numbers, serial, product."""
    out = []
    for tty_dir in sorted(glob.glob(os.path.join(sys_root, 'class', 'tty', 'ttyUSB*'))):
        dev = os.path.realpath(os.path.join(tty_dir, 'device'))
        while dev != '/' and not os.path.exists(os.path.join(dev, 'idVendor')):
            dev = os.path.dirname(dev)
        if read(os.path.join(dev, 'idVendor')) != f'{VID:04x}':
            continue
        out.append({'tty': os.path.basename(tty_dir), 'port': os.path.basename(dev),
                    'pid': read(os.path.join(dev, 'idProduct')),
                    'bus': int(read(os.path.join(dev, 'busnum')) or 0),
                    'address': int(read(os.path.join(dev, 'devnum')) or 0),
                    'serial': read(os.path.join(dev, 'serial')), 'product': read(os.path.join(dev, 'product')),
                    'path': dev})
    return out


def find_chip(arg, plugged):
    tty = os.path.basename(os.path.realpath(arg))
    for c in plugged:
        if c['tty'] == tty:
            return c
    raise Refused(f'{arg}：不是現在插著的 CP210x（先不帶參數執行，列出插著的）')


def check_serial(new, chip, plugged):
    if not SERIAL_RE.match(new):
        raise Refused(f'{new!r}：只能用英文、數字、. 和 -，最多 32 個字')
    for c in plugged:
        if c['tty'] != chip['tty'] and c['serial'] == new:
            raise Refused(f'{new}：/dev/{c["tty"]} 已經是這個序號，要選別的')
    if chip['serial'] == new:
        raise Refused(f'/dev/{chip["tty"]} 的序號已經是 {new}')


def string_descriptor(text):
    """A USB string descriptor: length, type 3, then UTF-16LE."""
    data = text.encode('utf-16-le')
    return bytes([len(data) + 2, 0x03]) + data


def write_serial(bus, address, new):
    """As root: check the chip, write the serial, make it reconnect."""
    import usb.core
    dev = usb.core.find(idVendor=VID, bus=bus, address=address)
    if dev is None:
        raise Refused(f'bus {bus} device {address}：找不到這個 CP210x（拔掉了？）')
    try:
        part = dev.ctrl_transfer(IN, CONFIG, REG_PART, 0, 1)[0]
        lock = dev.ctrl_transfer(IN, CONFIG, REG_LOCK, 0, 1)[0]
    except usb.core.USBError as e:
        raise Refused(f'讀不到晶片型號（{e}）：可能是仿製的晶片，不寫') from e
    if part not in PARTS:
        raise Refused(f'晶片型號 0x{part:02X} 不是 CP2101–CP2104，不寫（CP2102N 等的設定方式不同）')
    if lock != 0xFF:
        raise Refused(f'{PARTS[part]} 的設定已經鎖定（0x{lock:02X}），改不了')
    dev.ctrl_transfer(OUT, CONFIG, REG_SERIAL, 0, string_descriptor(new))
    try:
        dev.ctrl_transfer(OUT, CONFIG, REG_RESET, 0, None)
    except usb.core.USBError:
        pass                     # it disconnects while answering: expected
    return PARTS[part]


def wait_for(port, new, timeout=8.0):
    """The serial the chip at this USB port reports once it is back, or None."""
    end = time.time() + timeout
    serial = None
    while time.time() < end:
        time.sleep(0.5)
        serial = read(f'/sys/bus/usb/devices/{port}/serial')
        if serial == new:
            return serial
    return serial


def cmd_list():
    plugged = chips()
    if not plugged:
        print('沒有插著的 CP210x')
        return 0
    seen = {}
    for c in plugged:
        seen.setdefault(c['serial'], []).append(c['tty'])
    for c in plugged:
        dup = '  （序號重複）' if len(seen[c['serial']]) > 1 else ''
        print(f'  /dev/{c["tty"]:8s} USB 孔 {c["port"]:10s} 序號 {c["serial"] or "（沒有）":12s} {c["product"]}{dup}')
    return 0


def cmd_set(tty, new, yes):
    plugged = chips()
    chip = find_chip(tty, plugged)
    check_serial(new, chip, plugged)
    print(f'/dev/{chip["tty"]}（USB 孔 {chip["port"]}，{chip["product"]}）：序號 {chip["serial"]} → {new}')
    if not yes:
        if input('只改序號（VID、PID 不動），寫進晶片會一直留著。繼續？ [y/N] ').strip().lower() not in ('y', 'yes'):
            print('沒有寫入')
            return 1
    try:
        import usb.core  # noqa: F401
    except ImportError:
        raise Refused(f'需要 pyusb：{sys.executable} -m pip install pyusb')
    cmd = [sys.executable, os.path.abspath(__file__), '--write', str(chip['bus']), str(chip['address']), new]
    if os.geteuid() != 0:
        print('寫入（sudo）：', flush=True)
        cmd = ['sudo'] + cmd
    if subprocess.run(cmd).returncode != 0:
        return 1
    got = wait_for(chip['port'], new)
    if got == new:
        tty_now = next((c['tty'] for c in chips() if c['port'] == chip['port']), '?')
        print(f'完成：USB 孔 {chip["port"]} 的晶片現在是序號 {new}（/dev/{tty_now}）')
        print('接著用 usb_names.py 重新命名它（原本用舊序號認的名稱要先刪掉）')
        return 0
    print(f'晶片重新連線後的序號是 {got}，不是 {new}：拔掉再插回去看看；還是一樣的話，這顆晶片可能不接受寫入（仿製的）')
    return 1


def ask(prompt):
    try:
        return input(prompt).strip()
    except EOFError:
        print()
        raise KeyboardInterrupt


def menu():
    """Pick a chip, type its new serial, confirm; again until 0."""
    while True:
        plugged = chips()
        print('\n========== CP210x 轉接板的序號 ==========')
        if not plugged:
            print('沒有插著的 CP210x。插上之後按 Enter 重新掃描。')
        seen = {}
        for c in plugged:
            seen.setdefault(c['serial'], []).append(c['tty'])
        for i, c in enumerate(plugged, 1):
            dup = '  （序號重複）' if len(seen[c['serial']]) > 1 else ''
            print(f'  {i}. /dev/{c["tty"]:8s} USB 孔 {c["port"]:10s} 序號 {c["serial"] or "（沒有）":12s} {c["product"]}{dup}')
        a = ask(f'選一個要換序號的' + (f' [1-{len(plugged)}]' if plugged else '') + '（Enter 重新掃描，0 離開）：')
        if a == '0':
            return
        if not a.isdigit() or not 1 <= int(a) <= len(plugged):
            continue
        chip = plugged[int(a) - 1]
        new = ask('新序號（英文、數字、. 和 -，最多 32 個字，例如 LIDAR-T；直接按 Enter 取消）：')
        if not new:
            continue
        try:
            cmd_set(f'/dev/{chip["tty"]}', new, yes=False)
        except Refused as e:
            print(f'  {e}')


def main():
    if len(sys.argv) == 5 and sys.argv[1] == '--write':      # the root step, run by cmd_set
        try:
            part = write_serial(int(sys.argv[2]), int(sys.argv[3]), sys.argv[4])
        except Refused as e:
            print(e, file=sys.stderr)
            sys.exit(1)
        print(f'已寫入 {part}，讓它重新連線 ...', flush=True)
        return
    ap = argparse.ArgumentParser(description='給 CP210x USB 轉序列晶片換序號（只改序號）')
    sub = ap.add_subparsers(dest='cmd')
    sub.add_parser('list', help='列出插著的 CP210x')
    s = sub.add_parser('set', help='寫入新序號')
    s.add_argument('tty', help='/dev/ttyUSB0 之類')
    s.add_argument('serial', help='新序號：英文、數字、. 和 -，最多 32 個字')
    s.add_argument('--yes', action='store_true', help='不要再問')
    args = ap.parse_args()
    try:
        if args.cmd == 'set':
            sys.exit(cmd_set(args.tty, args.serial, args.yes))
        sys.exit(cmd_list() if args.cmd == 'list' else menu())
    except Refused as e:
        print(e, file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        sys.exit(130)


if __name__ == '__main__':
    main()
