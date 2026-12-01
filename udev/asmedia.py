#!/usr/bin/env python3
"""這台電腦的 ASMedia USB 控制器（PCI vendor 1b21、類別 USB）：看狀態、關掉 PCIe 省電、重置。

    python3 asmedia.py            不帶參數：TUI，每秒更新每個控制器的省電、上面接了什麼、
                                  系統紀錄裡它的錯誤；p 關掉省電、r 重置（會問）、q 離開
    python3 asmedia.py status     同樣的內容印一次
    python3 asmedia.py power      省電（ASPM L1.1、L1.2）還開著就關掉，到下次開機為止；
                                  已經關了就不出聲。適合在開始用上面的裝置前執行（要 sudo）
    python3 asmedia.py reset      重置所有 ASMedia 控制器（xhci_hcd 的 unbind、bind），
                                  ASMedia 孔上的裝置連不上時手動執行。先列出上面接了什麼，
                                  確認後才做（-y：不問）；上面的裝置斷線幾秒後自己回來

為什麼：ASMedia ASM2142/ASM3142 USB 控制器在 RealSense 的串流停掉再開時會卡住：實測省電開著時第一次
就卡，關掉後大約十次一次（realsense_d455 的 README）。卡住後上面的裝置全部連不上
（系統紀錄 journalctl -k 有 -110、unable to enumerate），拔插、重開驅動都沒用，只能重置控制器或重開機。

寫 /sys 要 root：不是 root 時用 sudo（沒有終端機可以問密碼時用 sudo -n，不行就放棄）。環境變數
ASMEDIA_SYS 換掉 /sys（測試用）。
"""
import argparse
import curses
import glob
import os
import re
import subprocess
import sys
import time

L1_SUBSTATES = ('l1_1_aspm', 'l1_2_aspm')
VENDOR = '0x1b21'
USB_CLASS = '0x0c03'        # PCI class: serial bus controller, USB
LOG_MINUTES = 10            # how far back the TUI reads the kernel log
LOG_WINDOW = f'-{LOG_MINUTES}min'
ERROR = re.compile(r'error -\d+|-110|unable to enumerate|[Ff]ailed|WARN|not responding|died')
NOT_ERROR = re.compile(r'non compliance|Unknown video format')    # every D455 gives these when plugged in
L1_NAMES = {'l1_1_aspm': 'L1.1', 'l1_2_aspm': 'L1.2'}


def sys_root():
    return os.environ.get('ASMEDIA_SYS', '/sys')


def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return ''


# ---------------------------------------------------------------- what is there
def controllers(root=None):
    """ASMedia USB 控制器的 PCI 位址。"""
    root = root or sys_root()
    return [os.path.basename(d) for d in sorted(glob.glob(os.path.join(root, 'bus', 'pci', 'devices', '*')))
            if _read(os.path.join(d, 'vendor')) == VENDOR and _read(os.path.join(d, 'class')).startswith(USB_CLASS)]


def buses(controller, root=None):
    """控制器的 USB bus：[(編號, 速度 Mb/s)]。"""
    root = root or sys_root()
    out = []
    for link in glob.glob(os.path.join(root, 'bus', 'usb', 'devices', 'usb*')):
        if os.path.realpath(link).endswith(f'/{controller}/{os.path.basename(link)}'):
            out.append((int(os.path.basename(link)[3:]), int(float(_read(os.path.join(link, 'speed')) or 0))))
    return sorted(out)


def plugged_in(controller, root=None):
    """控制器上的 USB 裝置：[(名稱, VID:PID, 速度, 產品名)]（不含 root hub 和介面）。"""
    root = root or sys_root()
    out = []
    for link in sorted(glob.glob(os.path.join(root, 'bus', 'usb', 'devices', '*'))):
        name = os.path.basename(link)
        if name.startswith('usb') or ':' in name:
            continue
        if f'/{controller}/usb' not in os.path.realpath(link):
            continue
        out.append((name, f'{_read(os.path.join(link, "idVendor"))}:{_read(os.path.join(link, "idProduct"))}',
                    _read(os.path.join(link, 'speed')), _read(os.path.join(link, 'product'))))
    return out


def l1_states(controller, root=None):
    """{'l1_1_aspm': '1', ...}：這個控制器有的 L1 省電開關（1 是開著）。"""
    root = root or sys_root()
    link = os.path.join(root, 'bus', 'pci', 'devices', controller, 'link')
    return {name: _read(os.path.join(link, name)) for name in L1_SUBSTATES if os.path.exists(os.path.join(link, name))}


# ---------------------------------------------------------------- the kernel log
def kernel_log(since=LOG_WINDOW):
    """journalctl -k 的行（讀不到就是空的）。"""
    try:
        return subprocess.run(['journalctl', '-k', '--since', since, '--no-pager', '-o', 'short'],
                              capture_output=True, text=True, timeout=5).stdout.splitlines()
    except (OSError, subprocess.SubprocessError):
        return []


def events(controller, bus_numbers, lines):
    """系統紀錄裡跟這個控制器有關的：[(時間, 內容, 是不是錯誤, 是不是重置)]。"""
    mine = re.compile(re.escape(controller) + '|' + '|'.join(
        rf'\busb {n}-|\busb{n}\b|\buvcvideo {n}-' for n in bus_numbers) if bus_numbers else re.escape(controller))
    out = []
    for line in lines:
        m = re.match(r'^\w{3} +\d+ (\d\d:\d\d:\d\d) \S+ kernel: (.*)$', line)
        if not m or not mine.search(m.group(2)):
            continue
        text = m.group(2)
        out.append((m.group(1), text, bool(ERROR.search(text)) and not NOT_ERROR.search(text),
                    f'{controller}: new USB bus registered' in text or f'{controller}: remove' in text))
    return out


def health(evs):
    """-> (錯誤數, 最後一個錯誤的時間)：只算最近一次重置之後的。"""
    since = max((k for k, e in enumerate(evs) if e[3]), default=-1)
    errors = [e for e in evs[since + 1:] if e[2]]
    return len(errors), (errors[-1][0] if errors else '')


# ---------------------------------------------------------------- doing
def write(path, value, interactive=None):
    """寫入 /sys：可以直接寫就寫，不然用 sudo。-> 成功與否。"""
    if os.access(path, os.W_OK):
        with open(path, 'w') as f:
            f.write(value)
        return True
    interactive = sys.stdin.isatty() if interactive is None else interactive
    sudo = ['sudo', 'tee', path] if interactive else ['sudo', '-n', 'tee', path]
    return subprocess.run(sudo, input=value, text=True, stdout=subprocess.DEVNULL,
                          stderr=None if interactive else subprocess.DEVNULL).returncode == 0


def power_off(controller, root=None, interactive=None):
    """關掉這個控制器還開著的 L1 省電。-> (關掉的, 成功與否)。"""
    root = root or sys_root()
    on = [name for name, value in l1_states(controller, root).items() if value == '1']
    ok = all([write(os.path.join(root, 'bus', 'pci', 'devices', controller, 'link', name), '0', interactive)
              for name in on])
    return on, ok


def reset_controller(controller, root=None, pause=2.0, interactive=None):
    """unbind、bind 這個控制器的 xhci_hcd。-> 錯誤訊息，成功是 ''。"""
    root = root or sys_root()
    driver = os.path.join(root, 'bus', 'pci', 'drivers', 'xhci_hcd')
    if not write(os.path.join(driver, 'unbind'), controller, interactive):
        return f'{controller} unbind 失敗（沒有 sudo？）'
    time.sleep(pause)
    if not write(os.path.join(driver, 'bind'), controller, interactive):
        return f'{controller} bind 失敗：這個控制器現在沒有驅動，重開機或再重置一次'
    return ''


# ---------------------------------------------------------------- text
def describe(controller, root=None, log=None):
    """一個控制器的狀態：幾行文字。log：kernel_log() 的行（None：不看系統紀錄）。"""
    bus_list = buses(controller, root)
    where = '、'.join(f'{n}（{"USB 3" if speed >= 5000 else "USB 2"}）' for n, speed in bus_list)
    states = l1_states(controller, root)
    saving = '、'.join(f'{L1_NAMES[n]} {v}' for n, v in states.items()) or '沒有 L1.1、L1.2 的開關'
    if states:
        saving += '（開著！）' if '1' in states.values() else '（關了）'
    head = f'{controller}  bus {where or "?"}  省電 {saving}'
    evs = []
    if log is not None:
        evs = events(controller, [n for n, _ in bus_list], log)
        count, last = health(evs)
        head += f'  最近一次重置後 {count} 個錯誤，最後 {last}：可能卡住了，按 r 重置' if count else '  正常'
    lines = [head]
    devices = plugged_in(controller, root)
    lines += [f'    {name}  {ids}  {speed}M  {product}' for name, ids, speed, product in devices] or ['    （沒有接東西）']
    return lines, evs


def status(root=None, log=None):
    lines = []
    for c in controllers(root):
        lines += describe(c, root, log)[0]
    return lines or ['這台電腦沒有 ASMedia USB 控制器。']


# ---------------------------------------------------------------- the commands
def power(root=None):
    """還開著的 L1 省電都關掉。-> 成功與否（沒有要關的也算成功，而且不出聲）。"""
    ok = True
    for c in controllers(root):
        on = [name for name, value in l1_states(c, root).items() if value == '1']
        if on:
            print(f'ASMedia USB 控制器 {c}：PCIe 省電（{"、".join(on)}）開著，它開著省電容易卡住，關掉（sudo）。')
            ok &= power_off(c, root)[1]
    if not ok:
        print(f'關不掉（沒有 sudo？）。手動執行：python3 {os.path.abspath(__file__)} power', file=sys.stderr)
    return ok


def reset(root=None, yes=False, pause=2.0, settle=3.0, ask=input):
    """重置所有 ASMedia 控制器，之後再確認省電是關的。-> 成功與否。"""
    cs = controllers(root)
    if not cs:
        print('這台電腦沒有 ASMedia USB 控制器。')
        return True
    print('\n'.join(status(root)))
    if not yes:
        print('重置會讓上面的裝置全部斷線幾秒，之後自己回來。')
        if not ask('重置？[y/N] ').strip().lower().startswith('y'):
            return False
    for c in cs:
        error = reset_controller(c, root, pause)
        if error:
            print(error, file=sys.stderr)
            return False
    time.sleep(settle)          # 上面的裝置回來
    print('重置好了。現在：')
    print('\n'.join(status(root)))
    return power(root)


# ---------------------------------------------------------------- the TUI
class Tui:
    KEYS = 'up/down 選控制器  p 關掉省電  r 重置這個控制器（會問）  q 離開'

    def __init__(self, root=None):
        self.root = root or sys_root()
        self.selected = 0
        self.message = ''
        self.pending = None         # (question, what to do on y)
        self.log, self.log_read = [], 0.0

    def sudo(self, screen):
        """有 sudo（不是 root、/sys 不能直接寫時）：先離開畫面問密碼。-> 成功與否。"""
        if os.geteuid() == 0 or subprocess.run(['sudo', '-n', 'true'], capture_output=True).returncode == 0:
            return True
        curses.def_prog_mode()
        curses.endwin()
        print('需要 sudo 才能寫 /sys：')
        ok = subprocess.run(['sudo', '-v']).returncode == 0
        curses.reset_prog_mode()
        screen.refresh()
        return ok

    def do_power(self, screen, c):
        if not any(v == '1' for v in l1_states(c, self.root).values()):
            self.message = f'{c} 的省電已經是關的。'
            return
        if self.root == '/sys' and not self.sudo(screen):
            self.message = '沒有 sudo，沒關。'
            return
        on, ok = power_off(c, self.root, interactive=False)
        self.message = f'{c}：關掉了 {"、".join(on)}（到下次開機為止）。' if ok else f'{c}：關不掉（sudo？）'

    def do_reset(self, screen, c):
        if self.root == '/sys' and not self.sudo(screen):
            self.message = '沒有 sudo，沒重置。'
            return
        self.message = f'重置 {c} 中 …'
        self.draw(screen)
        error = reset_controller(c, self.root, interactive=False)
        if error:
            self.message = error
            return
        time.sleep(3.0)
        on, _ok = power_off(c, self.root, interactive=False)
        self.message = f'{c} 重置好了' + (f'，順便關掉省電 {"、".join(on)}' if on else '') + '。'
        self.log_read = 0.0

    def key(self, screen, ch, cs):
        if self.pending:
            question, action = self.pending
            self.pending = None
            if ch in (ord('y'), ord('Y')):
                action()
            else:
                self.message = '沒做。'
            return
        if ch == curses.KEY_UP:
            self.selected = max(0, self.selected - 1)
        elif ch == curses.KEY_DOWN:
            self.selected = min(len(cs) - 1, self.selected + 1)
        elif not cs:
            return
        elif ch in (ord('p'), ord('P')):
            self.do_power(screen, cs[self.selected])
        elif ch in (ord('r'), ord('R')):
            c = cs[self.selected]
            names = ', '.join(d[0] for d in plugged_in(c, self.root)) or '沒有接東西'
            self.pending = (f'重置 {c}？上面的裝置（{names}）會斷線幾秒再回來。y/N',
                            lambda: self.do_reset(screen, c))
            self.message = self.pending[0]

    def lines(self, cs):
        if time.monotonic() - self.log_read > 2.0:
            self.log, self.log_read = kernel_log(), time.monotonic()
        out = ['asmedia  ASMedia USB 控制器（每秒更新）', '']
        evs = []
        for k, c in enumerate(cs):
            text, mine = describe(c, self.root, self.log)
            out.append(('> ' if k == self.selected else '  ') + text[0])
            out += text[1:]
            if k == self.selected:
                evs = mine
        if not cs:
            out.append('  這台電腦沒有 ASMedia USB 控制器。')
        out += ['', f'系統紀錄（選到的控制器，最近 {LOG_MINUTES} 分鐘，最新的在下面）：']
        out += [f'  {t} {text}' for t, text, _err, _reset in evs[-8:]] or ['  （沒有）']
        return out

    def draw(self, screen):
        cs = controllers(self.root)
        screen.erase()
        h, w = screen.getmaxyx()
        for y, line in enumerate((self.lines(cs) + ['', self.message, '', self.KEYS])[:h - 1]):
            attr = curses.A_REVERSE if line.startswith('> ') else (
                curses.A_BOLD if (ERROR.search(line) and not NOT_ERROR.search(line)) or '開著！' in line else 0)
            try:
                screen.addnstr(y, 0, line, w - 1, attr)
            except curses.error:
                pass
        screen.refresh()
        return cs

    def run(self, screen):
        curses.curs_set(0)
        screen.nodelay(True)
        screen.keypad(True)
        cs = []
        while True:
            ch = screen.getch()
            while ch != -1:
                if ch in (ord('q'), ord('Q')) and not self.pending:
                    return
                self.key(screen, ch, cs)
                ch = screen.getch()
            cs = self.draw(screen)
            self.selected = min(self.selected, max(0, len(cs) - 1))
            time.sleep(0.2)


def main():
    ap = argparse.ArgumentParser(description='ASMedia USB 控制器：狀態、關掉 PCIe 省電、重置',
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument('command', nargs='?', choices=['status', 'power', 'reset'], help='不給：TUI')
    ap.add_argument('-y', '--yes', action='store_true', help='reset 不問')
    args = ap.parse_args()
    if args.command == 'power':
        sys.exit(0 if power() else 1)
    if args.command == 'reset':
        sys.exit(0 if reset(yes=args.yes) else 1)
    if args.command == 'status' or not sys.stdout.isatty():
        print('\n'.join(status(log=kernel_log())))
        return
    try:
        curses.wrapper(Tui().run)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
