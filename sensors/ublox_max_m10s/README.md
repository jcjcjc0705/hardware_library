# ublox_max_m10s（開發中）

u-blox MAX-M10S GPS。這個 package 放：
- `tools/ublox.py`：UBX、NMEA 的解析，NAV-PVT 換成 NavSatFix 的欄位，GPS 的設定封包，兩種接法（直接接、接在集線板的 UART）；沒有 Qt、沒有 ROS。
- `tools/hub_gps.py`：`mega_hub_node.py`（`boards/mega_hub`）的外掛：接在集線板 UART 上的 GPS，發布 `sensor_msgs/NavSatFix`，所以不用 `ublox_gps`。
- `tools/gps_ui.py`：看定位和每顆衛星訊號的視窗。

## 接法

模組板（SR1513）只拉出 5 支腳，沒有 I2C，所以走 UART。接 Arduino Mega（`mega_hub`）時，用它的 Serial1–3 任一個：

| 模組板 | 意思 | 接到 Mega |
|---|---|---|
| `V` | 電源（板上有穩壓，5 V 或 3.3 V） | 5V |
| `G` | 地 | GND |
| `T` | GPS 送出 | 那個 UART 的 RX（Serial1 D19、Serial2 D17、Serial3 D15），直接接 |
| `R` | GPS 接收 | 那個 UART 的 TX（D18、D16、D14），經分壓 |
| `P` | PPS（每秒一個脈衝） | 還沒用 |

- **UART**：出廠是 38400 baud、3.3 V 電位。
  - GPS 的 T 直接接 Mega 的 RX。
  - Mega 的 TX 是 5 V，要經 1.5 kΩ / 2.2 kΩ 分壓（約 3.0 V）才接 R。
- **天線**：IPEX 頭壓進模組板背面的小座，陶瓷那面（銀色方塊）朝上、朝天空。
  - 離 USB 3 的線和 hub 遠一點：USB 3 的寬頻雜訊可能干擾 GPS（1575 MHz）。
- 背面圓形的是備用電池，讓重新上電後比較快定位。

## 驅動（`hub_gps.py`，`mega_hub_node.py` 的外掛）

接在集線板的 UART 上時，在板子的參數裡（見 `boards/mega_hub` 的 README）：

```yaml
    gps:
      plugin: ublox_max_m10s/hub_gps.py
      uart: 2                 # 它在板子上的 UART（Serial2）
      baud: 38400             # GPS 的（出廠 38400）
      topic: gps/fix          # 預設 <名稱>/fix
      frame_id: gps           # 預設 <名稱>
      period_ms: 200          # 多久解算一次（5 Hz）
```

- 每收到一個 NAV-PVT 發一個 `sensor_msgs/NavSatFix`：緯度、經度、WGS84 橢球高，共變異數取接收機回報的水平、垂直精度的平方。沒有 2D／3D 定位時 status −1，數值是 NaN。stamp 是那一幀第一個 byte 在板子上的時間，換到電腦的時鐘。
- 板子開機 1 s 後，以及超過 3 s 沒收到 NAV-PVT 時（拔掉、重開，或它的接收還關著），送 UBX-CFG-VALSET 到 GPS 的 RAM：UART 只輸出 UBX、每次解算送 NAV-PVT、每 `period_ms` 解算一次。只寫 RAM：GPS 斷電後會回到出廠設定，外掛會再設一次。
- Mega 重開時 TX 腳沒有輸出，分壓會把 GPS 的 R 拉到 0 V。GPS 收到 100 個以上的錯誤，會暫時關掉接收（送 `$GNTXT,...,More than 100 frame errors, UART1 RX disabled`），幾秒內恢復，所以要每 3 s 重設。

## 工具（`tools/`）

```bash
python3 tools/gps_ui.py --lang zh                                 # 開了再選接法
python3 tools/gps_ui.py --lang zh --port /dev/ttyUSB3             # 直接接，鮑率自動
python3 tools/gps_ui.py --lang zh --hub --uarts 1,2 --port /dev/ttyUSB0       # 集線板的 Serial1、Serial2
```

`gps_ui.py`（PyQt6）支援兩種接法，UBX、NMEA 的解析在 `ublox.py`（沒有 Qt）：

| 接法 | 怎麼接 |
|---|---|
| 直接接 | GPS 的 UART 接任何 3.3 V 的 USB 轉序列板（CP2102、CH340、FTDI），或只把 UART 原封不動轉到 USB 的板子。依序試 38400、9600、115200、230400 baud，聽到 UBX 或 NMEA 就用那個。出廠的 GPS 只送 NMEA，視窗會主動問 NAV-PVT（每秒 2 次），不改 GPS 的設定 |
| 接在集線板的 UART | 板子講 `mega_hub` 的 sensor hub 協定（Mega 的韌體就是），只轉送 bytes。`--uarts` 給哪幾個 UART（視窗裡也能改），給幾個就並排幾個面板，鮑率照選的（自動是 38400）。要 `mega_hub` 的 `hub.py`（`boards/` 和 `sensors/` 放在一起，或裝好的 `mega_hub` package） |

每一顆顯示：
- **定位**（NAV-PVT）：定位種類和是否有效、參與定位的衛星數、緯度經度、橢球高和海拔、水平和垂直精度、速度和方向、pDOP、UTC、NAV-PVT 的頻率。
- **衛星**：每秒向 GPS 要一次 NAV-SAT，每顆衛星的訊號強度（C/N0，dBHz）畫成長條，參與定位的是綠色。到室外時用來看天線擺得好不好、旁邊的 USB 3 有沒有干擾。
- **按鈕**：版本（MON-VER），以及熱、溫、冷啟動（只重啟 GNSS，RAM 裡的設定還在）。

這裡不會改 GPS 的設定，也不會存；GPS 沒有自己送 NAV-PVT 時（出廠只送 NMEA），視窗會主動要（每秒 2 次）。接在集線板上時，它跟板子上其他感測器、板子的 UI 共用同一個序列埠，一次只能開一個；驅動（`mega_hub_node.py`）開著時，要先讓它放開。

## 實測（2026-12-01）

- **出廠設定**：兩顆都每秒送一批 NMEA（GGA、RMC、GSA、GSV、GLL、VTG）。UBX-MON-VER 都回應 `ROM SPG 5.10`、協定 34.10、GPS;GLO;GAL;BDS;SBAS;QZSS。
- **設成 NAV-PVT 每 200 ms 後**：兩顆的 NAV-PVT 都是 5 Hz。
- 在室內，沒有定位。還沒在室外測過。
- 精度是公尺等級，沒有方向資訊。
