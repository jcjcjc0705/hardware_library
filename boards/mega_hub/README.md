# mega_hub（開發中）

Arduino Mega 2560 相容板當 USB 集線板，接本來沒有 USB 的 UART、類比感測器。板子不認識任何感測器：電腦告訴它開哪幾個 UART、什麼鮑率、讀哪些類比腳；UART 收到的 bytes 原封不動轉送（標上 Mega 自己的時間），類比腳換成 mV 送。每個感測器的意思由它自己的 package 處理（node 的外掛），就像 DM 馬達接在 `dm_usb2can` 上，板子只管傳輸。

## 腳位

| 通道 | 腳位 |
|---|---|
| Serial1 | RX1 D19、TX1 D18 |
| Serial2 | RX2 D17、TX2 D16 |
| Serial3 | RX3 D15、TX3 D14 |
| 類比 | A0–A15，0–5 V（ADC 以 Mega 的 5 V 當參考） |

- **3.3 V 的 UART 裝置**：它的 TX 直接接 Mega 的 RX（ATmega2560 3.0 V 以上就判成高電位）；Mega 的 TX 是 5 V，要經分壓才接它的 RX：TX → 1.5 kΩ → 裝置的 RX，RX → 2.2 kΩ → GND，約 3.0 V。直接接也通，但 3.3 V 晶片的腳最高約 3.6 V，超過時保護二極體會導通。
- **電源**：小感測器可以都從 Mega 的 USB 5 V 取電，GND 共地。5V 是電源排針上 3.3V 和 GND 中間那支；相容板最上面沒標字的孔是 NC，下一個標「5V」的是 IOREF。Mega 本身約 50 mA，USB 有 500 mA 的自恢復保險絲。
- **名稱**：CH340（`1a86:7523`）沒有序號，要固定名稱時，`udev/usb_names.py` 只能用插的 USB 孔命名，換孔要重新命名。
- **打開序列埠，Mega 會重開**：USB 晶片的 DTR 接到 RESET。約 2 s 後才有資料，第一包是版本。重開時、還有 UART 沒開的時候，TX 腳沒有輸出：接了分壓的話，裝置的 RX 會被拉到 0 V，收到一串錯誤（例如 u-blox GPS 會暫時關掉接收，`hub_gps.py` 因此每 3 s 重設一次，直到它回應）。
- **只放沒有 USB 的小感測器。** 有自己 USB 的（IMU、ToF、LiDAR、深度相機）各自走 USB：要最短路徑的不該因為 Mega 當機一起斷，資料量大的 Mega 的 USB（500 kbaud）裝不下。

## 韌體（`firmware/`）

在 container 裡編譯、燒錄（`Dockerfile`：arduino-cli 1.1.1、arduino:avr 1.8.6），主機只要有 docker：

| 檔案 | 內容 |
|---|---|
| `Dockerfile` | 編譯環境 |
| `firmware.sh` | `build`（第一次會先建 image）、`upload [埠]` |
| `mega_hub/mega_hub.ino` | 韌體（0.3.0） |

```bash
cd firmware
./firmware.sh build                 # build/mega_hub.ino.hex
./firmware.sh upload                # 燒進插在這台電腦的 Mega；也可以直接給埠：upload /dev/ttyUSB0
```

- Mega 要插在跑 `firmware.sh` 的那台電腦上，直接用它的 USB 燒，不用拔任何線。
- `upload` 會在 `/dev/serial/by-id` 找 Mega。相容板的 CH340 是 `usb-1a86_USB_Serial-if00-port0`。

### 做法

- **開機後什麼都不跑**：每個 UART 都關著，也不讀類比腳，直到電腦設定（`0x82`、`0x83`）。重開後要再設一次（node 和 `hub.Link` 收到版本封包就會重設）。
- **UART**：收到的 byte 在主迴圈讀出時記時間，再減去緩衝區裡排在它後面的 byte 數 × 一個 byte 的時間（10 bit）。湊到 96 個，或 3 個 byte 的時間都沒有新的，就送一包：一包裡的 bytes 是接連進來的，第 n 個的時間是 `t_us` + n 個 byte 的時間。電腦送給 UART 的資料先放進佇列，每圈只寫 UART 輸出緩衝放得下的量，不會卡住主迴圈。輸入緩衝是 64 bytes（38400 baud 可以撐約 16 ms）。
- **類比腳**：每 `sample_ms` 讀一次設定的腳，每 `period_ms` 送一包，每腳取最近 3 次的中位數（去掉感測器換值時不穩的那一次），換成 mV 再送：上層不管板子的 ADC 是幾 bit、參考電壓多少。
- **時間**：Mega 開機後的 µs（`micros()`，4 µs 一格，延伸成 64 bit）。
- **USB**：500000 baud。

### 封包格式（sensor hub 協定，版本 3）

這套協定不是 Mega 專用的：換一塊集線板，只要它的韌體講同一套協定，node、外掛和工具都不用改。

板子 → 電腦：

```
AA 55 | type u8 | source u8 | seq u16 | t_us u64 | len u16 | payload | crc u16
```

- 全部 little-endian。
- `seq` 每包加 1，看得出有沒有掉包。
- `t_us`：資料第一個 byte 進板子的時間。
- `crc`：CRC-16/CCITT（poly 0x1021、init 0xFFFF），算 type 到 payload。

| type | source | payload |
|---|---|---|
| 1 版本 | 255 板子 | 協定版本 u8，加文字，例如 `mega_hub 0.3.0 <編譯時間>`；開機時和收到 0x81 時送 |
| 2 狀態 | 255 板子 | 每秒一次，內容見下面 |
| 16 UART | 1–3（Serial1–3） | 那個 UART 收到的 bytes，最多 96 個 |
| 32 類比 | 0 | 序號 u8、腳位 u16（bit n 是 An）、每個腳位一個 u16 電壓（mV，腳位小的在前）；`t_us` 是最新一次讀取的時間 |

狀態封包：協定版本 u8、開機時間 ms u32；每個 UART（1–3）4 個 u32：鮑率（0 是關著）、讀到的 bytes、送出的包數、輸入緩衝滿了的次數（有 byte 掉了）；類比：腳位 u16、`sample_ms` u16、`period_ms` u16、送出的包數 u32；最後是指令的好、壞數 u32。

電腦 → 板子：`AA 55 | cmd u8 | target u8 | len u16 | payload | crc u16`（crc 算 cmd 到 payload，len 最多 256）。

| cmd | target | payload |
|---|---|---|
| `0x80` 寫 UART | 1–3 | 原封不動寫到那個 UART |
| `0x81` 要版本 | | |
| `0x82` 設 UART | 1–3 | 鮑率 u32；0 關掉，放開它的腳 |
| `0x83` 設類比腳 | | 腳位 u16、`sample_ms` u16、`period_ms` u16；腳位 0 是不讀 |

## 工具（`tools/`）

| 檔案 | 內容 |
|---|---|
| `hub.py` | 協定（`Reader`、`command`、`uart_set`、`analog_set`、`status`、`analog`）、`ClockOffset`（板子的時間換到電腦的時鐘），和 `Link`：背景讀序列埠，收到版本就重設 UART 和類比腳，把資料交給登記的 listener（`on_uart`、`on_analog`）。也能直接跑來看板子 |
| `mega_ui.py` | 板子的視窗（PyQt6）：韌體版本、已開機多久、傳輸量和 CRC 錯誤、時鐘跟這台電腦差多少；在這裡開 UART（鮑率）、類比腳，看每個 UART 每秒幾 bytes、板子的計數、最後收到的 bytes（當文字看），讀了幾支類比腳就列幾格電壓；問版本、重開板子 |

感測器自己的視窗也能經板子讀它：`ublox_max_m10s` 的 `gps_ui.py`（接在哪個 UART）、`gp2y0a02_ir` 的 `ir_ui.py`（哪幾支類比腳），它們用這裡的 `hub.py`（`boards/` 和 `sensors/` 放在一起，或裝好的 `mega_hub` package）。同一塊板子一次只能開一個。

要 pyserial（UI 還要 PyQt6），在 Mega 插著的那台電腦上跑：

```bash
python3 tools/mega_ui.py --lang zh [--port /dev/ttyUSB0]
python3 tools/hub.py --uart 1:38400 --analog 0-5        # 10 s：每個 UART 每秒幾 bytes 和最後的 bytes、類比腳的電壓
```

- `hub.py` 沒給 `--port` 時，找 `/dev/serial/by-id` 裡第一個 CH340 或 Arduino。UI 的序列埠清單先列 udev 規則取的名稱（`/dev/<資料夾>/<名稱>`），再列 `/dev/serial/by-id`、`ttyUSB*`、`ttyACM*`。
- 都獨佔打開序列埠：驅動（`mega_hub_node.py`）開著時，要先讓它放開。連線會讓 Mega 重開，約 2 s 後才有資料；沒收到版本時，`Link` 每 3 s 問一次。
- 板子講別的協定版本（例如還是舊韌體）時，不讀它的資料：`Link` 停下來，視窗說是哪個版本、要燒新韌體，然後斷線。讀序列埠時出了任何錯（格式讀不懂的封包只計數），視窗也會說原因再斷線，不會停在那裡沒反應。

## ROS 2（`scripts/mega_hub_node.py`）

node 只管板子：開序列埠、設定 UART 和類比腳、把資料交給每個感測器的外掛。外掛是感測器自己 package 裡的一個 Python 檔，裝在那個 package 的 `lib/` 下面。

```bash
ros2 run mega_hub mega_hub_node.py --ros-args -p port:=/dev/ttyUSB0 --params-file my_board.yaml
```

參數（例子見 `config/mega_hub.yaml`）：

| 參數 | 說明 |
|---|---|
| `port` | 板子的序列埠，必填 |
| `devices` | 板子上的感測器名稱；每一個的參數放在它的名稱底下 |
| `<名稱>.plugin` | `<package>/<檔名>`：那個 package 的 `lib/` 裡的外掛（或直接給檔案的路徑） |
| `<名稱>.uart`、`<名稱>.baud` | 它的 UART（1–3）和鮑率；不用 UART 就不寫 |
| `<名稱>.analog` | 它的類比腳（0–15）；不用就不寫 |
| `analog_sample_ms`、`analog_period_ms` | 類比腳多久讀一次（5 ms）、多久送一次（10 ms） |
| `<名稱>.*` | 外掛自己的參數，見它的 package 的 README |

兩個感測器不能用同一個 UART 或同一支類比腳。node 的名稱預設 `mega_hub`；外掛的 topic 是相對名稱，在 node 的 namespace 下（`~/...` 在 node 底下）。

現有的外掛：

| 外掛 | 感測器 | 發布 |
|---|---|---|
| `ublox_max_m10s/hub_gps.py` | u-blox GPS，一個 UART | `<名稱>/fix`（`sensor_msgs/NavSatFix`）；開機後把 GPS 設成每 200 ms 送 NAV-PVT |
| `gp2y0a02_ir/hub_ir.py` | GP2Y0A02 紅外線，一支類比腳一顆 | 每顆 `<它的名稱>/range`（`sensor_msgs/Range`），`~/<名稱>/voltages` |

**寫一個外掛**：檔案裡定義 `Plugin(node, name, board)`。建構時用 `node.declare_parameter(f'{name}.xxx', ...)` 宣告自己的參數、建 publisher；可以有這些方法，都在讀序列埠的那個執行緒裡呼叫：

- `on_start()`：板子開機、它的 UART 或腳位設好了（設定感測器的時機）。
- `on_uart(data, t_us)`：它的 UART 收到的 bytes，`t_us` 是第一個的板子時間；第 n 個是 `t_us + n * board.byte_us`。
- `on_analog(volts, t_us)`：`{腳位: 電壓}`，只有它的腳位。
- `tick()`：每秒 10 次。

`board` 有：`name`、`uart`、`baud`、`byte_us`、`pins`、`write(data)`（寫到它的 UART）、`stamp(t_us)`（板子時間換成這台電腦時鐘的 `builtin_interfaces/Time`）、`logger`。一個外掛出錯只記一次，不會停掉板子。

- **時間**：板子的時間換到電腦的時鐘上（`hub.ClockOffset`）。
  - Mega 相容板用陶瓷振盪器，時鐘可能差到 0.65%（實測一塊比電腦慢 6518 ppm，每秒差 6.5 ms），所以偏差不是固定值。
  - 把板子的時間每 0.5 s 分一格，每格取 USB 延遲最小的那一包（先扣掉已經估到的漂移），對最近 30 s 的這些點擬合一條直線，同時得到偏差和漂移。
  - 板子的時間倒退超過 1 s，就當成重開，從頭估。
- **啟動**：打開序列埠會讓 Mega 重開，約 2 s 後先收到版本（不會重開的板子，每 4 s 問一次，直到它回應）。協定版本不是 3 就不讀，記一行錯誤（請燒新韌體，每分鐘最多一次），每 2 s 重試。收到版本才設定 UART 和類比腳、呼叫外掛的 `on_start`；在那之前的封包不讀。
- **斷線**：序列埠不見，或超過 3 s 沒有封包（狀態封包每秒一個），就關掉，每 2 s 重試一次。
- **警告**：板子每秒回報的計數（輸入緩衝滿、壞指令）有增加時，會記一行警告；這邊 CRC 錯的封包也記。

## 實測

- 韌體 0.3.0 在 Mega 上（2026-12-02，`hub.py --uart 2:38400 --uart 1:38400 --analog 0-5`）：兩個 UART 各每秒 500 bytes（兩顆 GPS 的 NAV-PVT），A0–A5 每秒 100 筆；10 s 收到 1096 包，CRC 錯誤 0。
- node 和兩個外掛：用模擬的板子（pty，講協定 3）測過。node 設好 Serial1、Serial2 和 A0–A5，`hub_gps.py` 把模擬的 GPS 設成 NAV-PVT，NavSatFix 5.0 Hz，Range 100 Hz；`mega_ui.py`、`gps_ui.py`、`ir_ui.py` 都讀得到。
- 在 Mega 上（2026-12-01）：兩組分壓都接到 GND（TX 腳開上拉電阻讀到 0）、兩顆 GPS 都從自己的 TX 回應；從 stamp 到收到，類比 0.3–3.4 ms（中位數 2.5），UART 的資料要再加上傳完它的時間（100 bytes 在 38400 baud 是 26 ms）；Mega 的時鐘比電腦慢 6518 ppm。

## 還沒做的

- node 和兩個外掛在 Mega 上實測。
- UART 裝置的 PPS（D2、D3 是外部中斷）用來對時。
