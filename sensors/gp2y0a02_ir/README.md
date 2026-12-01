# gp2y0a02_ir（開發中）

GP2Y0A02YK0F 紅外線測距（類比輸出，20–150 cm）。它只輸出電壓，要有板子把它讀進來：感測器集線板（例如 `mega_hub` 的 Arduino Mega），或任何會把讀值印出來的板子。這個 package 放：
- `tools/ir_cal.py`：校正（擬合、讀寫校正檔）和換算成 Range 的距離；`tools/ir_source.py`：讀值從哪裡來。兩個都沒有 Qt、沒有 ROS。
- `tools/hub_ir.py`：`mega_hub_node.py`（`boards/mega_hub`）的外掛：接在集線板類比腳上的紅外線，每顆發布一個 `sensor_msgs/Range`。
- `tools/ir_ui.py`：看電壓、逐顆校正的視窗。

## 接法

- Arduino Mega 2560（`mega_hub` 的韌體）的 A0–A15 都能讀，接幾顆都行。
- **感測器的接頭**（2.0 mm 間距、3 腳，照規格書的腳位）：
  - ① Vo（訊號）→ 板子的類比輸入（A0–A5）
  - ② GND
  - ③ Vcc → 5 V
  - 附的線顏色每家不同，以腳位為準。
- **Mega 相容板的電源排針**：最上面沒標字的孔是 NC，下一個標「5V」的是 IOREF。感測器的 5 V 要接 3.3V 下面那個 5V。

## 感測器規格（Sharp 規格書）

| 項目 | 值 |
|---|---|
| 電源 | 4.5–5.5 V；每顆平均 33 mA，最大 50 mA |
| 輸出 | 150 cm 約 0.4 V，20 cm 約 2.5 V，15 cm 達到最高約 2.75 V；15 cm 以內反折往下掉 |
| 更新 | 每 38.3 ± 9.6 ms 量一次（約 26 Hz），換值時最多 5 ms 不穩 |
| 特性 | 輸出對 1/距離 大致是直線 |

## 驅動（`hub_ir.py`，`mega_hub_node.py` 的外掛）

接在集線板的類比腳上時，在板子的參數裡（見 `boards/mega_hub` 的 README）：

```yaml
    ir:
      plugin: gp2y0a02_ir/hub_ir.py
      analog: [0, 1, 2]           # 它們的腳位（A0–A2）
      names: [ir_front, ir_left, ir_right]   # 每顆的 topic <名稱>/range 和 frame（預設 <裝置名稱><腳位>）
      scale: [0.6037, 0.6037, 0.6037]        # d = scale × V^−exponent（m），每顆的（ir_ui.py 擬合）
      exponent: [1.16, 1.16, 1.16]
      min_range: 0.2              # m：規格書的 20–150 cm
      max_range: 1.5
      field_of_view: 0.1          # rad：窄光束（規格書沒給角度）
```

- 板子每送一包類比讀值（`analog_period_ms`，預設 10 ms），每顆發一個 `<名稱>/range`（`sensor_msgs/Range`，INFRARED，frame 是它的名稱）：超過 `max_range` 是 +inf（前面沒東西），`min_range` 以內是 −inf（REP 117）。約 15 cm 以內讀值會反折、讀得比較遠：那麼近的東西分不出來。
- 電壓另外發在 `~/<裝置名稱>/voltages`（`std_msgs/Float32MultiArray`，V，照腳位順序），校正時用。
- stamp 是板子上最新一次讀取的時間，換到電腦的時鐘。沒給 `scale`、`exponent` 時，每顆用規格書的典型曲線。
- Mega 的韌體每 5 ms 讀一次，每腳取最近 3 次的中位數（去掉感測器換值時不穩的那一次），換成 mV 再送：上層不管板子的 ADC 是幾 bit、參考電壓多少。

## 工具（`tools/`）

```bash
python3 tools/ir_ui.py --lang zh                                     # 開了再選接法
python3 tools/ir_ui.py --lang zh --hub --port /dev/ttyUSB0           # 集線板的 A0–A5
python3 tools/ir_ui.py --lang zh --port /dev/ttyACM0 --baud 115200 --unit 1023@5V    # 任何會印數字的板子
python3 tools/ir_ui.py --hub --pins 8-10 --names front,left,right --config my_robot/board.yaml   # 哪幾支腳、名稱、校正檔
```

`ir_ui.py`（PyQt6）支援兩種板子，資料來源在 `ir_source.py`：

| 接法 | 板子要做的 |
|---|---|
| 經集線板 | 講 `mega_hub` 的 sensor hub 協定（Mega 的韌體就是），類比腳以 mV 送上來。讀哪幾支腳由 `--pins` 或視窗裡的「腳位」給（預設 A0–A5，例如 `0-4`、`0-6`），給幾支就列幾路：板子看不出哪支腳有接感測器（沒接的腳會跟著前一路的電壓飄）。要 `mega_hub` 的 `hub.py`（`boards/` 和 `sensors/` 放在一起，或裝好的 `mega_hub` package） |
| 文字（任何板子） | 每讀一次，從序列埠印一行數字（A0、A1… 的順序，用空白或逗號隔開，最多 16 個），印幾個就列幾路。數字可以是電壓（V）、毫伏（mV），或 ADC 值：0–1023 對 5 V（10-bit、5 V 的板子，例如 Uno、Mega），0–4095 對 3.3 V（12-bit、3.3 V 的板子，例如 ESP32、Pico） |

文字模式的最簡單例子（Uno、Mega，選「ADC 0–1023 對 5 V」、115200）：

```cpp
void setup() { Serial.begin(115200); }
void loop() {
  for (int i = 0; i < 6; i++) { Serial.print(analogRead(A0 + i)); Serial.print(i < 5 ? ' ' : '\n'); }
  delay(20);
}
```

輸入標成它的腳位（A0…）；`--names` 給每一路一個名稱（例如裝在哪裡），會接在後面顯示。

視窗裡有：
- **即時**：六顆的電壓（最近 0.2 s 的中位數）和照校正檔換算的距離。電壓最高的那一顆超過 1 V 時，那一列會框紅：在一顆前面擋手，就看得出它接在哪一個輸入。
- **曲線**：六路電壓最近 10 s 的變化。
- **校正**：
  1. 選一顆，在它正前方放一塊平的淺色板子，依序放在表格裡的每個距離（預設 20、30、50、80、120 cm，可以改；記錄最後一列時會多一列，填上距離就能再量）。
  2. 每個距離按「記錄」，取 2 s 的中位數。
  3. 都量完按「擬合」，算出 d = scale × V^−exponent，表格會列出每一點的誤差。
  4. 按「寫入」，寫進校正檔（只改這一顆在 `scale:`、`exponent:` 兩行裡的值；檔案裡還沒有它前面幾顆的值時，先補上規格書的曲線）。校正檔是 `--config` 給的，通常是機器人自己的板子參數（上面的格式）；沒給時，寫這裡的 `config/ir_calibration.yaml`。node 啟動時才會讀。

序列埠清單先列 udev 規則取的名稱（`/dev/<資料夾>/<名稱>`），再列 `/dev/serial/by-id`、`ttyUSB*`、`ttyACM*`。接在集線板上時，它跟板子上其他感測器、板子的 UI 共用同一個序列埠，一次只能開一個；驅動（`mega_hub_node.py`）開著時，要先讓它放開。

## 實測（2026-12-01）

- 一顆接 A0：20 cm 2.4 V、50 cm 1.3 V、前方空曠約 0.2 V，跟規格書的曲線一致。
- 6 顆依序在前面約 20 cm 擋手，都升到 2.1–3.6 V，移開後回到 0–0.4 V。
- 沒接上的類比腳不會讀到 0，會跟著前一路飄（ADC 的取樣電容留著上一路的電壓）。所以光看讀值，分不出線有沒有插上，要擋手確認。

## 要注意

- **ADC 的解析度**：用預設的 5 V 參考時，每格約 4.9 mV。150 cm 附近輸出每公分只變約 3 mV，所以一格約 1.6 cm。改用內部 2.56 V 參考可以細一倍：20 cm 時約 2.5 V，剛好還在範圍內；更近時會飽和，但那已經是反折區，反而容易認出來。
- **類比線長、旁邊有馬達電源線時**：
  - 雜訊的來源：馬達電流會在地線上造成電位差，PWM 也會耦合進類比線。
  - 對策：
    - 輸出線和自己的地線絞在一起，必要時用有遮罩的線。
    - 感測器的地線單獨拉回板子，不要跟馬達電源共用回路。
    - 在板子的輸入端加 RC 低通濾波，例如 1 kΩ 加 1 µF，時間常數 1 ms，遠小於 38 ms 的更新週期。
    - 每顆感測器旁邊加 10 µF 以上的電容。它的紅外線 LED 是脈衝驅動，會在電源上造成尖峰。
- **電源**：6 顆最多 300 mA。從 Mega 的 USB 5 V 取電時，ADC 也拿這個 5 V 當參考，USB 電壓變動時，讀值會跟著變（約 1–2%）。
- **量程**：20–150 cm，20 cm 以內讀值會反折，量不到更近的。
