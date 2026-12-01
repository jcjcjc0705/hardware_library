# ydlidar_tmini_plus

YDLIDAR T-mini Plus 2D LiDAR。這個 package 放驅動的設定（`config/`）和直接跟 LiDAR 通訊的工具（`tools/`）；驅動是 YDLIDAR 官方的 `ydlidar_ros2_driver`，每顆 LiDAR 開一個它的 node。

## 驅動

Jazzy 沒有 apt 套件，要從原始碼建。驗證過的版本：

| 原始碼 | commit | 裝到 |
|---|---|---|
| [YDLidar-SDK](https://github.com/YDLIDAR/YDLidar-SDK) | `e008f32` | `/usr/local`（`libydlidar_sdk.a`） |
| [ydlidar_ros2_driver](https://github.com/YDLIDAR/ydlidar_ros2_driver)（humble 分支） | `fea86b6` | workspace 的 `src/`，跟其他 package 一起 colcon build |

在 Jazzy 上照原樣就能建，只有沒用到參數的警告。掃描停著時，驅動每 50 ms 記一次「Failed to get scan data」的 ERROR，可以在建置前把那一行改成最多每 5 秒一次。

驅動在自己的 namespace 下發：

- `scan`：`sensor_msgs/LaserScan`，SensorDataQoS（best effort），frame 是給它的 `frame_id`。
- `point_cloud`：同一圈的點，`sensor_msgs/PointCloud`。
- 服務 `stop_scan`、`start_scan`（`std_srvs/Empty`）：停下或重新開始掃描，馬達也跟著停或轉。

要注意的兩件事：

- YDLidar-SDK 開序列埠時不上鎖，別的程式也打得開，兩邊會各讀到一部分的資料。要避免，就在啟動驅動前先用 flock 鎖住序列埠（跟 `hw_transport::SerialPort`、pyserial 的 `exclusive=True` 同一種鎖），驅動跑著時一直鎖著；`tools/` 都是這樣獨佔開的。
- LiDAR 斷過電，掃描頻率回到預設的 6 Hz，驅動啟動時才會設成設定檔的值。所以序列埠斷掉又回來時，重新啟動驅動比靠它的 `auto_reconnect` 可靠。

## 接線和電源

- LiDAR 的 GH1.25-4P 線接附的 USB 轉接板（CP2102）。轉接板的 Type-C（USB_DATA）接電腦或 hub，資料和電都走這條。
- 轉接板另有一個 Micro USB（USB_PWR）可以補電。開機瞬間每顆 0.84–1.0 A，運轉時 0.34–0.48 A，原廠建議每顆 5 V 1 A。兩顆都只接 USB_DATA、插在同一個 USB 2.0 hub 上，實測可以正常啟動；hub 沒有外接電源時要算好電流。
- 同款轉接板的序號都一樣（0001）。用 `udev/cp210x_serial.py` 換成各自的序號，再用 `udev/usb_names.py` 依序號取名，插哪個孔都行。

## 設定

驅動照順序吃設定檔，後面的蓋過前面的：

- `config/tmini_plus.yaml`：以驅動附的 `params/Tmini.yaml` 為底，對過使用手冊和規格書；也有 `frequency` 和 `ignore_array`。
- 每顆 LiDAR 可以再給一個只有自己的 `frequency`、`ignore_array` 的檔案，放在 `tmini_plus.yaml` 後面。`tmini_ui.py --config` 寫的就是這兩行。

`port`、`frame_id` 由啟動驅動的人給。

| 參數 | 值 | 說明 |
|---|---|---|
| `baudrate` | 230400 | 規格書：230400 8N1，3.3 V |
| `lidar_type` | 1 | 三角測距 |
| `sample_rate` | 4 | 每秒 4000 點 |
| `frequency` | 10.0 | 每秒幾圈，6–12。10 Hz 時一圈約 400 點（0.9°）；6 Hz 時約 670 點（0.54°） |
| `fixed_resolution` | true | 每圈固定點數（430），`LaserScan` 的長度不會變 |
| `reversion`、`inverted` | true、true | 逆時針，照 ROS 的慣例 |
| `range_min`、`range_max` | 0.05、12.0 m | 規格書：0.05–12 m（反射率 80 %），反射率 10 % 時 4 m |
| `ignore_array` | 空白 | 要遮掉的角度範圍，`"a1,a2,b1,b2"`：ROS 的角度（度，−180–180），這些角度的距離變成 0。LiDAR 裝好後用 `tmini_ui.py` 量被擋住的角度 |
| `auto_reconnect` | true | 序列埠斷掉時重新連線 |

## 工具

直接跟 LiDAR 通訊，不經過 ROS。要 pyserial；視窗還要 PyQt6（ROS 環境裡：`apt install python3-pyqt6`，或 `ros2 run ydlidar_tmini_plus tmini_ui.py`）。驅動開著序列埠時，要先讓它放開。

```bash
cd tools
python3 tmini.py --port /dev/ttyUSB0          # 只讀：型號、韌體、序號、狀態、頻率、3 秒的掃描
python3 tmini_ui.py --lang zh --port /dev/ttyUSB0
python3 tmini_ui.py --config my_robot/lidar_back.yaml --flipped    # 寫進這顆自己的設定檔；倒裝的
```

序列埠清單先列 udev 規則取的名稱（`/dev/<資料夾>/<名稱>`），再列 `/dev/serial/by-id`、`ttyUSB*`、`ttyACM*`；連上時顯示它的 udev 名稱。

`tmini_ui.py`（版面跟 `cmp10a_ui.py` 一樣）：

- 左邊：型號、韌體、硬體版本、序號、狀態；即時的掃描頻率（實測和 LiDAR 回報的）、每圈點數和有回波的點數、最近的回波（距離和角度）、被標成玻璃或陽光的點、傳輸量和校驗錯誤；開始、停止掃描。
- 掃描圖：從上方看的一圈，角度可以用 ROS 的（x 朝上，跟驅動的 `scan` 一樣，逆時針）或 LiDAR 本身的（它的 0° 朝上，順時針；ROS 角度 = 180° − LiDAR 角度）。點的顏色是強度，最近的回波用橘色圈起來；滑鼠移到點上看角度、距離、強度；滾輪縮放；`ignore_array` 的範圍用紅色顯示；可以把最近 20 圈存成 JSON。
- 設定：讀取、設定 LiDAR 的掃描頻率；寫進設定檔（`--config`，或按「選擇…」換一個；預設是 `config/tmini_plus.yaml`）；讀取資訊和狀態、重新啟動 LiDAR。
- 校正：
  - 朝哪個方向：放一個細的東西，比其他東西都靠近 LiDAR，先放機身正前方按「前方」，再放機身左邊按「左邊」。前方算出 URDF 裡 LiDAR 的 rpy（正放 `0 0 yaw`；倒裝 `3.14159265 0 yaw`，勾「倒裝」或 `--flipped`）；左邊檢查轉向，正放應該是 +90°，倒裝 −90°，差 180° 表示掃描被鏡像或裝反。比「忽略比這更近的」更近的回波（線、保護罩）不算。
  - 遮住的角度：LiDAR 裝好、旁邊沒有別的東西時按「量測」，大部分圈（預設 80 %）都有比 0.20 m 更近回波的角度，每邊加寬 1° 後就是 `ignore_array`，可以先改再寫進設定檔。

`tmini.py` 的協定照 YDLidar-SDK（上面那個 commit 的 `src/YDlidarDriver.cpp`）：指令 `A5 <cmd>`，回應 `A5 5A <長度> <類型> <資料>`；掃描封包 `AA 55`、CT（bit 0 是一圈的第一包，其他位元是 0.1 Hz 的頻率）、點數、起訖角度、XOR 校驗，每點強度 1 byte、距離 2 bytes（1/4 mm，低 2 位元是玻璃、陽光的標記）。T-mini 不需要角度修正。

## 實測

兩顆，都只接 USB_DATA，同一個 USB 2.0 hub：

- 型號代碼 151（Tmini Plus），韌體 1.2，硬體版本 1，SDK 1.2.20。
- 兩顆都是 10.04 Hz，間隔 0.099–0.100 s；每圈 430 點，室內約 260–300 點有回波。
- 驅動啟動到開始掃描約 0.8–0.9 s。開始掃描後的前幾個封包會有幾個 checksum error 和「Real points 440 > fixed points 430」，之後就沒有。
- `stop_scan` 後 `scan` 停發；`start_scan` 後恢復 10 Hz。
- 直接通訊（`tmini.py`）：開始掃描後約 0.5 s 收到回應，馬達約 2 s 到 10 Hz（第一圈 3 Hz、0.5 s 時 5.7 Hz）；穩定後每圈 406 點，0 個校驗錯誤。
- 掃描頻率：設成 8.3 Hz 後實測 8.37 Hz；掃描中設定會先停再開。設定值在 LiDAR 重新啟動（`A5 80`）後還在，斷電後回到 6 Hz。
