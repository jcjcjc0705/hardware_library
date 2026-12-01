# cmp10a_imu_hardware

Yahboom CMP10A 十軸 IMU 的 ros2_control SensorInterface：`cmp10a_imu_hardware/Cmp10aImu`，WitMotion 協定，走模組自己的 USB 序列埠（`hw_transport::SerialPort`）。另有讀寫模組設定、校正用的視窗。

USB 轉序列晶片是 CP2102，裝了金屬殼的模組只能用 USB。CP2102 的序號常常都是 0001，同款的轉接板分不出來：`udev/cp210x_serial.py` 可以換成自己的序號，再用 `udev/usb_names.py` 依序號取名，插哪個孔都行。

## 參數

`<hardware>`（`urdf/cmp10a_imu.xacro` 的 `cmp10a_imu_hardware` macro）：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `port` | 必填 | 序列埠，例如 `/dev/ttyUSB0` |
| `baud` | `230400` | 跟模組的設定一樣（用 `cmp10a_ui.py` 改） |
| `state_timeout` | `0.1` | 超過這麼多秒沒收到完整的一組，值變成 NaN。用的程式把 NaN 當成沒有 IMU，不會當成靜止站著 |
| `axes` | `x y z` | IMU 怎麼裝：機身 x、y、z 各是 IMU 的哪一軸，例如 `-y x z`（IMU 繞 z 轉了 +90°）。只接受旋轉，不接受鏡像 |

## Interface

一個 `<sensor>`，state interface 照 `imu_sensor_broadcaster`：`orientation.x/y/z/w`、`angular_velocity.x/y/z`、`linear_acceleration.x/y/z`（可只宣告一部分）。都是機身座標：角速度 rad/s；`linear_acceleration` 是比力，m/s²，正立靜止時 z 約 +9.81。四元數是機身在模組世界座標裡的姿態：六軸時上電的 yaw 是 0。

## 行為

- **configure**：開序列埠（獨佔，開著時 `cmp10a_ui.py` 打不開）；收到第一個封包就繼續（實測 11–16 ms），0.3 s 都沒有資料才失敗：configure 的時候 controller_manager 的迴圈是停的，太久會讓其他設備逾時；讀 RSW、RRATE、AXIS6。宣告的 interface 需要的封包沒開就失敗：加速度 0x51、角速度 0x52、四元數 0x59。頻率低於 100 Hz、或是九軸時發出警告。不會寫入模組。
- **read**：不等待，把上一個週期以來收到的全部讀進來，取最新的完整一組，也就是同一個輸出週期的加速度、角速度、四元數。模組 200 Hz，controller 100 Hz，每個週期取兩組中的後一組。
- **斷線**：拔掉或序列埠出錯時，值變成 NaN，每秒重開一次，插回去就恢復。
- **cleanup / shutdown**：關序列埠。

## 工具

| 檔案 | 用途 |
|---|---|
| `tools/cmp10a_ui.py` | PyQt6 視窗，排版跟 `damiao_hardware` 的 `dm_motor_ui.py` 一樣。功能：即時數值和曲線；設定（讀取、寫入 RAM、存入 flash）；全部暫存器；加速度計水平校正；航向歸零；靜止量測存成 JSON；恢復原廠設定 |
| `tools/cmp10a.py` | 上面那個視窗用的函式庫。直接執行是唯讀檢查：印出設定、頻率、2 秒的靜止統計 |

```bash
python3 tools/cmp10a_ui.py --lang zh [--port /dev/ttyUSB0]    # 視窗（要 PyQt6 和 pyserial）
python3 tools/cmp10a.py [--port /dev/ttyUSB0]                  # 唯讀
# 裝好這個 package 的 ROS 環境裡：ros2 run cmp10a_imu_hardware cmp10a.py（視窗要 PyQt6：apt install python3-pyqt6）
```

序列埠清單先列 udev 規則取的名稱（`/dev/<資料夾>/<名稱>`），再列 `/dev/serial/by-id`、`ttyUSB*`、`ttyACM*`。

- 寫入是寫進模組的 RAM，立刻生效，但斷電會恢復；要按「存入 flash」才會保留。設定分頁的狀態列會顯示「已寫入 RAM，還沒存入 flash」。
- 改 baud 時，工具跟著切換；新速率收不到資料就切回原本的。
- 「建議值」會填入下表的設定，按寫入、存入 flash 才會生效。
- 驅動在跑時序列埠被它佔著，先放開，用完再恢復（回到 active 會重新 configure，檢查一次設定）：

```bash
ros2 control set_hardware_component_state <它的 component> unconfigured
# ... cmp10a_ui.py ...
ros2 control set_hardware_component_state <它的 component> active
```

- 視窗開著時，即時狀態每 0.2 s 寫進 `/tmp/cmp10a_ui_telemetry.json`（環境變數 `CMP10A_TELEMETRY`），給其他程式讀。

## 建議的設定

「建議值」填入的設定，也是驅動預期的（configure 會檢查輸出和頻率）：

| 項目 | 設定 |
|---|---|
| baud | 230400（暫存器 BAUD 0x04 = 0x07） |
| 輸出 | 加速度 0x51、角速度 0x52、角度 0x53、四元數 0x59（RSW 0x02 = 0x020E），各 200 Hz（RRATE 0x03 = 0x0B） |
| 演算法 | 六軸，不用磁力計（AXIS6 0x24 = 1）：yaw 由陀螺儀累加，上電時是 0 |
| 內部頻寬 | 188 Hz（BANDWIDTH 0x1F = 0x01） |
| 陀螺儀靜止門檻 | 0（GYROCALITHR 0x61；出廠 1000）。設 0 關不掉靜止歸零，行為跟 1000 一樣（見下） |
| 陀螺儀靜止判定時間 | 5000 ms（GYROCALTIME 0x63，沒改） |
| z 軸角速度歸零 | 判定時間 500 ms、門檻 300（WZTIME 0x6E、WZSTATIC 0x6F，沒改；名稱是推測的） |
| 沒改的 | ORIENT 0x23 = 0（水平）、LEDOFF 0x1B = 0 |

## 實測

一顆模組（韌體 0x4708，2026-11-27），上面的設定。靜止（20 s）：
- 每 5.01 ms 收到一組 4 個封包（44 bytes，一次 USB 讀取），99% 在 4.77–5.21 ms，最長 6.52 ms。一組在線上要 1.91 ms。
- 加速度雜訊 std 約 0.006 m/s²（1 LSB = 4.79 mm/s²），|g| 9.819。
- 四元數長度 1.0000。
- 角度封包（0x53）有扣掉角度參考值 XREFROLL、YREFPITCH（0x79、0x7A，現在是 −118、21 → 0.65°、0.12°），四元數（0x59）沒有：靜止時角度封包 roll 0.65°、pitch −0.20°，四元數算出 0.01°、−0.09°，跟加速度算的傾斜（0.006°、−0.09°）一致。驅動用四元數；`cmp10a_ui.py` 的「角度」是角度封包。

陀螺儀（平放在桌上用手轉）：
- 靜止約 5 s（GYROCALTIME）後三軸都輸出剛好 0，陀螺儀偏移暫存器（GXOFFSET 0x08–GZOFFSET 0x0A）跟著變：模組在重新估偏差。剛停下的那 5 s，x、y 有 0.1–0.5 °/s 的偏差，雜訊 std 約 0.04 °/s。
- z 軸接近 0 的小角速度（約 0.1 °/s 以下）常輸出成 0，所以靜止時 yaw 不漂。
- 慢轉不會被吃掉：轉 90°（14 s）再用 31 s 慢慢轉回（平均 2.8 °/s），z 積分 −88.05° 與 +87.38°，全部加起來 +0.09°，模組的 yaw 輸出前後差 0.03°。

驅動（只有這顆 IMU 的 ros2_control，controller 100 Hz）：
- configure 讀到 230400 baud、200 Hz（量到 202）、六軸；`imu_sensor_broadcaster` 的 topic 99.99 Hz。
- 驅動開著時 `cmp10a.py` 打不開序列埠，會提示上面的指令；unconfigured 之後可以用，回到 active 後恢復 100 Hz。
- 拔掉再插回：0.11 s 沒資料就改發 NaN，接著發現序列埠斷了；插回後約 2 s 自己重新接上，恢復 100 Hz。元件一直是 active，沒有被 controller_manager 停掉。插回後 yaw 從 0 開始（六軸每次上電歸零）。斷電再上電後，模組的設定（230400 baud、200 Hz、六軸、188 Hz）都還在。

## 注意

- 換成六軸後，官方要求重做加速度計水平校正：裝好之後在視窗裡做。
- 磁力計靠近馬達時不可靠，所以用六軸（AXIS6 = 1）。
- 裝法不是正立時，用 `axes` 參數。
