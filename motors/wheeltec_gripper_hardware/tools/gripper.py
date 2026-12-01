#!/usr/bin/env python3
"""WHEELTEC MS42DC 步進電機機械爪 控制函式庫

撥碼開關 2 決定 USB 串口使用哪一套協議，兩套不能同時使用：
  ON  → 串口控制模式，7B 協議：動作控制都在這裡
  OFF → 上位機模式，  7A 協議：電流、零點、設備參數

以下內容依手冊、官方上位機反組譯、機械爪韌體 V3.0（4.9 圈版）反組譯及實機測試整理。

7B 協議：下行 11 bytes
  7B | 地址 | 模式 | 方向 | 細分 | 資料H 資料L | 速度H 速度L | XOR | 7D
  方向 1 閉合(順時針)、0 張開(逆時針)；速度 = rad/s x10
  模式 0 查詢
  模式 2 相對位置：資料 = 角度 x10。韌體把位置目標限制在 20~1764 度
  模式 3 速度：資料 = 電流 mA（同時改變運行電流，直到重新上電）；速度 0 = 停止
  模式 1、4 在夾爪韌體上不要用：1 在 USB 上測試沒作用，但 CAN 上會讓馬達慢慢轉（見下方 CAN）；
  4 是單圈歸零定位，不受行程限制，會讓夾爪轉過頭
  回饋 9 bytes：地址 | 到位 | 速度 2B | 角度 4B | XOR

7A 協議：上下行皆 16 bytes
  7A | 指令 | 資料 8B | 通訊接口 | 閒置失能 | 閒置分鐘 | 回饋方式 | XOR(前 14) | 7B
  每個封包最後 4 個資料 byte 都帶目前設定（與官方上位機相同）
  指令 08 讀參數、09 恢復出廠、0A 歸零、0B 角度校準、0E 電流、0F 保存參數
  （0C 速度、0D 位置在夾爪韌體上無效或方向錯誤，所以沒有提供）

CAN（接口一、二，CanGripper）：標準幀，CAN ID = 地址，預設 1 Mbps
  下行：7B 協議中間的 7 個 byte（模式 | 方向 | 細分 | 資料 2B | 速度 2B），補 0 到 8 bytes
  查詢：模式 0（實測）。⚠️ 不要送手冊寫的 01 00 00 ...（模式 1、細分 0）：沒有回應，
        而且送出後馬達開始以約 2 度/秒往閉合方向慢慢轉，送停止才停（2026-10-14 實測）
  回饋：ID 固定 0x0A，8 bytes：地址 | 到位 | 速度 2B | 角度 4B（USB 版拿掉校驗）
  7A 協議塞不進 CAN 幀，上位機模式只能走 USB

達妙 USB2CAN（DmCanGripper）：機器人上的接法，夾爪跟手臂的 DM 馬達在同一條匯流排、同一個轉接器
  CAN 幀同上，地址預設 5（DM 用 CAN ID 1–4）
  轉接器是 921600 baud 的虛擬序列埠：送出 30 bytes（55 AA 開頭，CAN ID 小端在 [13][14]，資料在 [21:29]），
  收到 16 bytes（AA 開頭、55 結尾，[1] = 0x11 是收到的 CAN 幀，[3:7] CAN ID，[7:15] 資料）
  ⚠️ 匯流排上有 DM 時不要對 DM 的 CAN ID 送查詢：全 0 的 8 bytes 對 DM 是 MIT 指令。scan() 會先避開

位置目標（target）：相對位置從韌體內部的目標起算，這個目標讀不到（2026-11-20 經達妙 USB2CAN 實測）
  完整開／合之後是 20／1764 度；相對移動把它加減角度，結果限制在 20–1764
  上電、速度模式、停止之後是 0：之後的相對移動從 0 起算（例如閉合 10 度會停在 20）
  動作指令都約 100 ms 後才開始動，回饋的「到位」也那時才變 0；相對移動完成時「到位」= 1，角度等於目標
  （誤差 0.2 度內）。夾到物體停住時目標仍是指令的角度，「到位」= 0
  停止之後「到位」不可靠：靜止時停止，「到位」可能一直是 1，所以剛連線時不能拿它判斷目標
  target 記下已知的目標，只有完整開／合之後才算知道（剛連線、速度、停止、歸零之後是 None）
  move_to() 用它把絕對角度換成相對移動。get_status() 在最後一個相對移動 0.5 秒後讀到「到位」、
  角度卻跟 target 差 2 度以上時（漏掉一幀指令），以角度為準
"""
import threading
import time
from functools import reduce

import serial
from serial.tools import list_ports

CH9102 = (0x1A86, 0x55D4)  # 主板上的 USB 轉串口晶片
CAN_ADAPTER = (0x1A86, 0x7523)  # USB 轉 CAN 轉接器（CH340）
DM_USB2CAN = (0x2E88, 0x4603)  # 達妙 USB2CAN（HDSC CDC），手臂的 DM 馬達也在上面

# 7B 協議
CLOSE, OPEN = 1, 0
MODE_QUERY, MODE_RELATIVE, MODE_SPEED = 0, 2, 3
FULL_OPEN_ANGLE, FULL_CLOSE_ANGLE = 20, 1764  # 4.9 圈版韌體的行程
FULL_STROKE = 1800                            # 開／合時送出的角度，超過行程由韌體限制在兩端
STALE_REACHED = 0.5     # 秒：相對移動之後，「到位」還可能是舊值的時間（實測約 100 ms）
RESYNC_TOLERANCE = 2.0  # 度：到位時角度與 target 差超過這個，就以角度為準
NOT_SYNCED = ("位置目標尚未同步：剛連線、用過速度控制、停止或歸零之後，"
              "請先按一次「張開」或「閉合」（完整行程）再做相對移動")

# 7A 協議
CMD_GET_PARAMS, CMD_FACTORY_RESET, CMD_GO_ZERO, CMD_CALIBRATE = 0x08, 0x09, 0x0A, 0x0B
CMD_CURRENT, CMD_SAVE_PARAMS = 0x0E, 0x0F

SUBDIVS = (2, 4, 8, 16, 32)
ADDRESSES = tuple(range(1, 19))
CAN_BAUDS = (1000000, 500000, 250000, 125000, 100000, 50000, 20000, 10000, 5000)
UART_BAUDS = (1200, 2400, 4800, 9600, 19200, 38400, 57600, 76800, 115200,
              230400, 256000, 460800, 512000, 921600)
IDLE_MINUTES = (1, 3, 5, 10, 30)
MAX_SPEED = 42.0       # rad/s
MAX_ANGLE = 6553.5     # 度，兩個 byte / 10
MAX_CURRENT = 1200     # mA
DEFAULT_CURRENT = 1000  # mA，官方上位機的預設值
FACTORY_SETTINGS = {"interface": "CAN", "idle_disable": False, "idle_minutes": 1, "feedback": "request"}

# CAN
FEEDBACK_ID = 0x0A  # 夾爪回饋固定用這個 ID，資料第一個 byte 是地址

# USB 轉 CAN 轉接器的序列協議（常見的 CH340 USB-CAN 分析儀），電腦端鮑率固定 2 Mbps
#   設定 20 bytes：AA 55 12 | CAN 鮑率代碼 | 幀類型 1=標準 | 過濾 ID 4B | 遮罩 4B | 模式 0=正常 | 01 | 00 x4 | 校驗
#                  校驗 = 第 3~19 個 byte 相加取低 8 位
#   資料幀：AA | C0 + 資料長度（擴展幀再 +20）| ID 低位在前（標準幀 2B、擴展幀 4B）| 資料 | 55
ADAPTER_BAUD = 2000000
ADAPTER_SPEED_CODES = {1000000: 0x01, 800000: 0x02, 500000: 0x03, 400000: 0x04, 250000: 0x05,
                       200000: 0x06, 125000: 0x07, 100000: 0x08, 50000: 0x09, 20000: 0x0A,
                       10000: 0x0B, 5000: 0x0C}  # 只實測過 1 Mbps

# 達妙 USB2CAN 的序列協議（與 DM 馬達的 dm_motor.py 相同），CAN 鮑率固定 1 Mbps
DM_BAUD = 921600
DM_ADDRESS = 5  # 機器人上夾爪的地址（docs/ARCHITECTURE.md 的 CAN ID 表）
_DM_TX = bytes([0x55, 0xAA, 0x1E, 0x03, 0x01, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
DM_PARAM_ID = 0x7FF  # DM 讀寫暫存器的 ID：用來找出匯流排上的 DM，避開它們的 CAN ID
DM_WRITE_GAP = 0.005  # 秒，兩次寫入之間的最短間隔


def xor(data):
    return reduce(lambda a, b: a ^ b, data, 0)


def list_serial_ports(prefer=CH9102):
    """列出 USB 串口，prefer（預設夾爪的 CH9102）排最前面。"""
    ports = [p for p in list_ports.comports() if p.vid is not None]
    ports.sort(key=lambda p: (p.vid, p.pid) != prefer)
    return [p.device for p in ports]


def find_port(ids=CH9102):
    for p in list_ports.comports():
        if (p.vid, p.pid) == ids:
            return p.device
    return None


def _status(p):
    """回饋的 地址 | 到位 | 速度 2B | 角度 4B 轉成 dict。"""
    return {"reached": bool(p[1]),
            "speed": int.from_bytes(p[2:4], "big") / 10,
            "angle": int.from_bytes(p[4:8], "big", signed=True) / 10}


def _adapter_settings(can_baud):
    b = [0xAA, 0x55, 0x12, ADAPTER_SPEED_CODES[can_baud], 0x01] + [0] * 8 + [0x00, 0x01, 0, 0, 0, 0]
    return bytes(b + [sum(b[2:]) & 0xFF])


def _adapter_frame(can_id, data):
    """標準資料幀包成轉接器的封包。"""
    return bytes([0xAA, 0xC0 | len(data), can_id & 0xFF, can_id >> 8]) + bytes(data) + b"\x55"


def _adapter_frames(buf):
    """從轉接器送來的位元組切出 CAN 幀，回傳 [(ID, 資料)]，不完整的封包略過。"""
    frames, i = [], 0
    while i < len(buf) - 1:
        info = buf[i + 1]
        if buf[i] == 0xAA and info & 0xC0 == 0xC0:
            id_len = 4 if info & 0x20 else 2
            start, end = i + 2 + id_len, i + 2 + id_len + (info & 0x0F)
            if end < len(buf) and buf[end] == 0x55:
                frames.append((int.from_bytes(buf[i + 2:start], "little"), buf[start:end]))
                i = end + 1
                continue
        i += 1
    return frames


def _dm_frame(can_id, data):
    """標準資料幀包成達妙 USB2CAN 的 30 bytes 封包，資料補到 8 bytes。"""
    f = bytearray(_DM_TX)
    f[13], f[14] = can_id & 0xFF, can_id >> 8
    f[21:29] = bytes(data).ljust(8, b"\x00")
    return bytes(f)


def _dm_frames(buf):
    """從達妙 USB2CAN 送來的位元組切出收到的 CAN 幀，回傳 [(ID, 資料)]。"""
    frames, i = [], 0
    while i + 16 <= len(buf):
        if buf[i] == 0xAA and buf[i + 15] == 0x55:
            if buf[i + 1] == 0x11:
                dlc = min(buf[i + 2] & 0x0F, 8)
                frames.append((int.from_bytes(buf[i + 3:i + 7], "little"), buf[i + 7:i + 7 + dlc]))
            i += 16
        else:
            i += 1
    return frames


def _check(name, value, low, high):
    if not low <= value <= high:
        raise ValueError(f"{name}需在 {low}~{high} 之間（目前 {value}）")


def _check_choice(name, value, choices):
    if value not in choices:
        raise ValueError(f"{name}只能是 {choices}（目前 {value}）")


class Gripper:
    def __init__(self, port=None, baud=115200, addr=1, subdiv=32, log=print, exclusive=False):
        port = port or find_port()
        if port is None:
            raise RuntimeError("找不到夾爪（CH9102, 1a86:55d4），請確認 USB 已接上")
        _check_choice("細分值", subdiv, SUBDIVS)
        self.addr, self.subdiv, self.log = addr, subdiv, log
        self.settings = dict(FACTORY_SETTINGS)
        # 韌體的位置目標只有完整開／合後才確定；速度模式、停止、歸零之後就不知道了（見開頭的「位置目標」）
        self.target_synced = False
        self.target = None  # 已知的位置目標（度），target_synced 為 False 時是 None
        self._sent_at = time.monotonic()  # 最後一個相對移動的時間
        self._lock = threading.Lock()
        self.ser = serial.Serial(port, baud, timeout=0.05, exclusive=exclusive)
        self.port = port
        time.sleep(0.2)  # 剛開串口時第一個封包偶爾會遺失
        self.ser.reset_input_buffer()

    # ---------- 連線 ----------

    def disconnect(self):
        """關閉串口。"""
        self.ser.close()

    def _fmt(self, data):
        """收發紀錄的顯示格式。"""
        return data.hex(" ").upper()

    def _send(self, frame):
        self.log("TX " + self._fmt(frame))
        self.ser.write(frame)

    def _transact(self, frame, parse, timeout, attempts=2):
        """送出封包並等待 parse() 認得的回覆，逾時重送一次，仍無回應回傳 None。"""
        with self._lock:
            for _ in range(attempts):
                self.ser.reset_input_buffer()
                self._send(frame)
                result = self._receive(parse, timeout)
                if result is not None:
                    return result
            return None

    def _receive(self, parse, timeout):
        buf = b""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            buf += self.ser.read(64)
            result = parse(buf)
            if result is not None:
                self.log("RX " + self._fmt(buf))
                return result
        self.log("RX " + (self._fmt(buf) or "(無回應)"))
        return None

    # ---------- 串口控制模式（撥碼 2 = ON，7B 協議）----------

    def _wrap(self, payload):
        """7 個資料 byte 包成 USB 封包：7B | 地址 | 資料 | XOR | 7D。"""
        body = bytes([0x7B, self.addr]) + bytes(payload)
        return body + bytes([xor(body), 0x7D])

    def _send_7b(self, mode, direction, data, speed, subdiv=None):
        s = round(speed * 10)
        payload = [mode, direction, self.subdiv if subdiv is None else subdiv,
                   data >> 8, data & 0xFF, s >> 8, s & 0xFF]
        with self._lock:
            self._send(self._wrap(payload))
            if mode == MODE_RELATIVE:
                self._sent_at = time.monotonic()

    def _parse_status(self, buf):
        for i in range(len(buf) - 8):
            p = buf[i:i + 9]
            if p[0] == self.addr and xor(p[:8]) == p[8]:
                return _status(p)
        return None

    def close(self, speed=20):
        """完整閉合；夾到物體會判斷堵轉自動停止。"""
        _check("速度", speed, 0.1, MAX_SPEED)
        self._send_7b(MODE_RELATIVE, CLOSE, FULL_STROKE * 10, speed)
        self.target_synced, self.target = True, float(FULL_CLOSE_ANGLE)

    def open(self, speed=20):
        """完整張開到全開位置。"""
        _check("速度", speed, 0.1, MAX_SPEED)
        self._send_7b(MODE_RELATIVE, OPEN, FULL_STROKE * 10, speed)
        self.target_synced, self.target = True, float(FULL_OPEN_ANGLE)

    def _unsync(self):
        self.target_synced, self.target = False, None

    def move_relative(self, direction, angle, speed):
        """相對位置：從上一個位置目標往 direction（CLOSE/OPEN）轉 angle 度。

        需先完整開／合過一次（target_synced 為 True）；夾到物體後要放開請用 open()。
        """
        _check_choice("方向", direction, (CLOSE, OPEN))
        _check("角度", angle, 0, MAX_ANGLE)
        _check("速度", speed, 0.1, MAX_SPEED)
        if not self.target_synced:
            raise RuntimeError(NOT_SYNCED)
        self._send_7b(MODE_RELATIVE, direction, round(angle * 10), speed)
        step = angle if direction == CLOSE else -angle
        self.target = min(FULL_CLOSE_ANGLE, max(FULL_OPEN_ANGLE, self.target + step))

    def move_to(self, angle, speed):
        """絕對位置：轉到 angle 度（全開～全閉之間），換算成從位置目標起算的相對移動。

        跟 move_relative() 一樣需要先同步位置目標；夾到物體停住時，目標仍是指令的角度，照樣可用。
        """
        _check("角度", angle, FULL_OPEN_ANGLE, FULL_CLOSE_ANGLE)
        if not self.target_synced:
            raise RuntimeError(NOT_SYNCED)
        delta = round((angle - self.target) * 10) / 10
        if delta:
            self.move_relative(CLOSE if delta > 0 else OPEN, abs(delta), speed)

    def run_speed(self, direction, speed, current=DEFAULT_CURRENT):
        """速度模式：以 speed rad/s 持續轉動，直到 stop() 或堵轉。

        current（mA）會成為運行電流，之後的開合也沿用，直到重新上電或上位機重設。
        """
        _check_choice("方向", direction, (CLOSE, OPEN))
        _check("速度", speed, 0.1, MAX_SPEED)
        _check("電流", current, 1, MAX_CURRENT)
        self._send_7b(MODE_SPEED, direction, int(current), speed)
        self._unsync()

    def stop(self, current=DEFAULT_CURRENT):
        """停止轉動（速度模式、速度 0），停止後保持 current mA 的力矩。"""
        _check("電流", current, 1, MAX_CURRENT)
        self._send_7b(MODE_SPEED, CLOSE, int(current), 0)
        self._unsync()

    def set_npn_speed(self, speed):
        """設定 NPN 接口（接口三）開合速度，重新上電恢復 28 rad/s。"""
        _check("速度", speed, 0.1, MAX_SPEED)
        self._send_7b(MODE_RELATIVE, CLOSE, 0, speed)

    def get_status(self, timeout=0.5):
        """查詢狀態，回傳 {reached, speed(rad/s), angle(度)}，無回應回傳 None。

        實測 angle 約 20.8（全開）~ 1762.8（全閉）；閉合方向轉動時 speed 回報 0。
        已知位置目標時，最後一個相對移動 0.5 秒後回報「到位」、角度卻跟目標不符，就以角度為準。
        """
        st = self._transact(self._wrap([MODE_QUERY] + [0] * 6), self._parse_status, timeout)
        if (st and st["reached"] and self.target_synced
                and time.monotonic() - self._sent_at > STALE_REACHED):
            if abs(st["angle"] - self.target) > RESYNC_TOLERANCE:
                self.log(f"位置目標 {self.target:.1f} 與到位的角度 {st['angle']:.1f} 不符（漏掉指令？），以角度為準")
                self.target = st["angle"]
        return st

    def read_feedback(self, timeout=0.2):
        """不送請求，直接讀取主動回饋（設備的數據回饋需先在上位機模式設為「固定頻率」）。"""
        with self._lock:
            return self._receive(self._parse_status, timeout)

    def wait_done(self, timeout=15.0):
        """輪詢到「到位」或角度不再變化（夾到物體堵轉）為止，逾時回傳 None。

        實測閉合（順時針）轉動時回饋速度一律是 0，所以不能用速度判斷是否停止。
        """
        time.sleep(0.2)
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            st = self.get_status()
            if st:
                if st["reached"] or (last is not None and abs(st["angle"] - last) < 0.3):
                    return st
                last = st["angle"]
            time.sleep(0.2)
        return None

    # ---------- 上位機模式（撥碼 2 = OFF，7A 協議）----------

    def _frame_7a(self, cmd, data=b""):
        s = self.settings
        tail = bytes([s["interface"] == "CAN", s["idle_disable"], s["idle_minutes"], s["feedback"] == "fixed"])
        body = bytes([0x7A, cmd]) + bytes(data).ljust(8, b"\x00") + tail
        return body + bytes([xor(body), 0x7B])

    @staticmethod
    def _parse_7a(buf):
        for i in range(len(buf) - 15):
            f = buf[i:i + 16]
            if f[0] == 0x7A and f[15] == 0x7B and xor(f[:14]) == f[14]:
                return f
        return None

    def _send_7a(self, cmd, data=b""):
        with self._lock:
            self._send(self._frame_7a(cmd, data))

    def set_current(self, ma):
        """設定運行電流（= 夾持力），掉電保存。位置模式下韌體最低以約 700 mA 運行。"""
        _check("電流", ma, 1, MAX_CURRENT)
        ma = int(ma)
        self._send_7a(CMD_CURRENT, [ma >> 8, ma & 0xFF])

    def get_current(self, timeout=0.5):
        """讀取運行電流 mA，無回應回傳 None。"""
        f = self._transact(self._frame_7a(CMD_CURRENT), self._parse_7a, timeout)
        return None if f is None else f[12] << 8 | f[13]

    def go_zero(self):
        """電機歸零：轉到單圈零點。⚠️ 不受夾爪行程限制，在行程兩端使用可能轉過頭。"""
        self._send_7a(CMD_GO_ZERO, [1])
        self._unsync()

    def calibrate_zero(self):
        """角度校準：把目前位置設為單圈零點（只影響「電機歸零」的目標位置）。"""
        self._send_7a(CMD_CALIBRATE, [1])
        self._unsync()

    def get_params(self, timeout=0.5):
        """讀取設備參數，回傳 dict，無回應回傳 None。"""
        f = self._transact(self._frame_7a(CMD_GET_PARAMS, [1]), self._parse_7a, timeout)
        if f is None:
            return None
        v = f[1]
        params = {
            "version": f"{v // 100}.{v // 10 % 10}.{v % 10}",
            "subdiv": f[2],
            "addr": f[3],
            "can_baud": int.from_bytes(f[4:7], "big"),
            "uart_baud": int.from_bytes(f[7:10], "big"),
            "interface": "CAN" if f[10] == 1 else "USART",
            "idle_disable": f[11] == 1,
            "idle_minutes": f[12],
            "feedback": "fixed" if f[13] == 1 else "request",
        }
        if params["idle_minutes"] in IDLE_MINUTES:
            self.settings = {k: params[k] for k in FACTORY_SETTINGS}
        return params

    def save_params(self, subdiv, addr, can_baud, uart_baud, interface, idle_disable, idle_minutes, feedback):
        """寫入並保存設備參數（掉電保存）。

        interface: "CAN" / "USART"（接口一、二的通訊方式，USB 不受影響）
        feedback:  "request" 請求回饋 / "fixed" 固定頻率 20 Hz 主動回饋
        改了地址後，串口控制模式要把 self.addr 改成新地址才能控制。
        """
        _check_choice("細分值", subdiv, SUBDIVS)
        _check_choice("地址", addr, ADDRESSES)
        _check_choice("CAN 鮑率", can_baud, CAN_BAUDS)
        _check_choice("串口鮑率", uart_baud, UART_BAUDS)
        _check_choice("通訊接口", interface, ("CAN", "USART"))
        _check_choice("閒置時間", idle_minutes, IDLE_MINUTES)
        _check_choice("回饋方式", feedback, ("request", "fixed"))
        self.settings = {"interface": interface, "idle_disable": bool(idle_disable),
                         "idle_minutes": idle_minutes, "feedback": feedback}
        data = (bytes([subdiv, addr]) + can_baud.to_bytes(3, "big") + uart_baud.to_bytes(3, "big"))
        self._send_7a(CMD_SAVE_PARAMS, data)

    def factory_reset(self):
        """恢復出廠參數：細分 32、地址 1、CAN、CAN 1M、串口 115200、不失能。"""
        self._send_7a(CMD_FACTORY_RESET, [1])
        self.settings = dict(FACTORY_SETTINGS)


class CanGripper(Gripper):
    """經 USB 轉 CAN 轉接器控制，接夾爪的接口一或二。

    開合、相對位置、速度、停止、NPN 速度、狀態查詢都跟 USB 相同；
    上位機模式（電流、零點、設備參數）只能用 USB 的 Gripper。
    """

    def __init__(self, port=None, can_baud=1000000, addr=1, subdiv=32, log=print):
        _check_choice("CAN 鮑率", can_baud, CAN_BAUDS)
        port = port or find_port(CAN_ADAPTER)
        if port is None:
            raise RuntimeError("找不到 USB 轉 CAN 轉接器（CH340, 1a86:7523），請確認 USB 已接上")
        super().__init__(port, ADAPTER_BAUD, addr, subdiv, log)
        self.can_baud = can_baud
        self.log(f"轉接器設定：CAN {can_baud} bps、標準幀、不過濾")
        self.ser.write(_adapter_settings(can_baud))
        time.sleep(0.2)  # 轉接器設定後馬上送的第一幀會遺失（實測）

    def _fmt(self, data):
        frames = _adapter_frames(data)
        if not frames:
            return data.hex(" ").upper()
        return "   ".join(f"ID {i:03X} [{len(d)}] {d.hex(' ').upper()}" for i, d in frames)

    def _wrap(self, payload):
        """CAN ID = 地址，7 個資料 byte 補到 8 個（原廠範例送的資料長度是 8）。"""
        return _adapter_frame(self.addr, bytes(payload).ljust(8, b"\x00"))

    def _parse_status(self, buf):
        for can_id, data in _adapter_frames(buf):
            if can_id == FEEDBACK_ID and len(data) == 8 and data[0] == self.addr:
                return _status(data)
        return None

    def _frame_7a(self, cmd, data=b""):
        raise RuntimeError("上位機模式（電流、零點、設備參數）只能用 USB 連線")


class DmCanGripper(Gripper):
    """經達妙 USB2CAN 控制：機器人上的接法，夾爪跟手臂的 DM 馬達在同一條匯流排。

    動作與狀態查詢跟 CanGripper 相同；上位機模式（電流、零點、設備參數）只能用 USB 的 Gripper。
    序列埠以獨佔方式開啟，同一時間只能有一個程式使用轉接器（包括 ros2_control）。
    """

    def __init__(self, port=None, addr=DM_ADDRESS, subdiv=32, log=print):
        port = port or find_port(DM_USB2CAN)
        if port is None:
            raise RuntimeError("找不到達妙 USB2CAN（2e88:4603），請確認 USB 已接上")
        self._written_at = 0.0
        super().__init__(port, DM_BAUD, addr, subdiv, log, exclusive=True)

    def _send(self, frame):
        """兩幀之間至少隔 DM_WRITE_GAP：緊接著寫兩次，轉接器會丟掉後一幀（2026-11-20 實測，隔 20 ms 沒問題）。"""
        wait = self._written_at + DM_WRITE_GAP - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        super()._send(frame)
        self._written_at = time.monotonic()

    def disconnect(self):
        """關閉前先把還在路上的回覆讀完：停止讀取後才到的回覆會卡在轉接器裡，
        之後每收到一幀才推出一幀舊的（dm_motor.py 的 close() 有同樣的處理）。"""
        time.sleep(0.1)
        self.ser.read(self.ser.in_waiting or 1)
        self.ser.close()

    def _fmt(self, data):
        frames = _dm_frames(data)
        if frames:
            return "   ".join(f"ID {i:03X} [{len(d)}] {d.hex(' ').upper()}" for i, d in frames)
        if len(data) == len(_DM_TX) and data[:2] == b"\x55\xAA":
            return f"ID {data[13] | data[14] << 8:03X} [8] {data[21:29].hex(' ').upper()}"
        return data.hex(" ").upper()

    def _wrap(self, payload):
        """CAN ID = 地址，7 個資料 byte 補到 8 個。"""
        return _dm_frame(self.addr, payload)

    def _parse_status(self, buf):
        for can_id, data in _dm_frames(buf):
            if can_id == FEEDBACK_ID and len(data) == 8 and data[0] == self.addr:
                return _status(data)
        return None

    def _frame_7a(self, cmd, data=b""):
        raise RuntimeError("上位機模式（電流、零點、設備參數）只能用 USB 連線")

    def dm_ids(self, ids=range(1, 16), settle=0.3):
        """匯流排上回應的 DM 馬達 CAN ID（在 0x7FF 讀 CAN ID 暫存器，不會讓馬達動）。"""
        with self._lock:
            self.ser.reset_input_buffer()
            for i in ids:
                self.ser.write(_dm_frame(DM_PARAM_ID, [i, 0, 0x33, 0x08, 0, 0, 0, 0]))
                time.sleep(0.005)
            buf, deadline = b"", time.monotonic() + settle
            while time.monotonic() < deadline:
                buf += self.ser.read(256)
        return sorted({d[0] for _, d in _dm_frames(buf) if len(d) == 8 and d[2] == 0x33 and d[3] == 0x08})

    def scan(self, addresses=ADDRESSES):
        """回應查詢的夾爪地址。先找出 DM 的 CAN ID 並跳過：全 0 的查詢幀對 DM 是 MIT 指令。"""
        skip = set(self.dm_ids())
        found, addr, known = [], self.addr, (self.target_synced, self.target)
        log, self.log = self.log, (lambda m: None)
        try:
            for a in addresses:
                if a in skip:
                    continue
                self.addr = a
                if self.get_status(timeout=0.05) is not None:
                    found.append(a)
        finally:
            self.addr, self.log = addr, log
            self.target_synced, self.target = known  # get_status() 可能拿別的地址同步了
        return found, sorted(skip)
