# oid_wheel_hardware

OIDelec OID-MINI-CAN 輪轂馬達驅動器的 ros2_control SystemInterface：`oid_wheel_hardware/OidWheelSystem`，速度模式，可接任何 `hw_transport` 開發板。

## 參數

`<hardware>`：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `transport` | 必填 | 開發板的 transport plugin，例如 `dm_usb2can/Usb2Can` |
| `port` | 必填 | 開發板的 port |
| `transport.<名稱>` | | 傳給 transport 的參數 |
| `feedback_timeout` | `1.0` | 超過此秒數沒有轉速回覆時，`read()` 回傳 ERROR。跟 DM 共用同一個達妙 USB2CAN 時，流量大時回覆會被轉接器延遲（`damiao_hardware` 的 README），所以跟 DM 一樣是 1 s |
| `heartbeat_period` | `0.05` | 心跳間隔，應小於驅動器心跳逾時（U-FOC 設定，約 1 s）的一半 |
| `max_frame_rate` | `100` | 每秒送給每個驅動器的幀數上限，與控制頻率無關 |

`<joint>`：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `can_id` | 必填 | 驅動器的 CAN ID |
| `pole_pairs` | `10` | 馬達極對數，erpm = rpm × 極對數 |
| `max_velocity` | `30` | 速度指令夾在 ±此值內（rad/s，關節端）；量測轉速超過 1.25 倍 + 2 時停止輪子並回傳 ERROR |
| `accel`、`decel` | `0` | 速度模式的加減速（rad/s²，關節端），啟動時送出；0 表示沿用驅動器內儲存的設定 |

## Interface

| | 名稱 |
|---|---|
| command | `velocity` |
| state | `position`、`velocity`、`current`（A，只有大小，驅動器不回報正負）、`temperature_driver`、`voltage`、`error`（驅動器故障碼，0 表示無故障） |

`urdf/oid_wheel.xacro` 提供 `oid_wheel_hardware` 與 `oid_wheel_joint` 兩個 macro。

## 行為

- **configure**：查詢故障碼，確認驅動器有回應且無故障。
- **activate**：送出電流 0，清除驅動器內殘留的目標，避免心跳恢復時依舊指令轉動；送出 `accel`/`decel`。
- **write**：每個週期最多送一幀，且每秒不超過 `max_frame_rate`，依序輪替：控制（到期時送心跳，否則在指令改變或需要重送時送速度指令，否則查詢轉速）、轉速查詢、控制、其他查詢（位置、故障、電流、溫度、電壓輪流，位置佔一半）。以預設值計，轉速約 50 Hz 更新、位置約 12.5 Hz。
  - 限制每個週期一幀的原因見 `dm_usb2can` 的 README：連續送出多幀給此驅動器會使達妙 USB2CAN 進入慢速模式。
- **read**：轉速回覆逾時、驅動器回報故障、或超過速度保護時回傳 ERROR。
- **deactivate / shutdown / error**：送出電流 0；心跳隨之停止，驅動器在逾時後釋放馬達。

## 除錯工具

`ros2 run oid_wheel_hardware oid_tui.py --port <port> [--ids 5] [--max-velocity 10] [--accel 20] [--decel 20]`：終端介面，建立於 `tools/oid_wheel.py`。使用前須讓 ros2_control 釋放該 port（見 hardware_library 的 README）。不給 `--ids` 時會對 ID 1–16 送故障查詢，包括同一條匯流排上其他裝置的 ID。

每個迴圈只送一筆查詢（轉速與其他項目輪流）。開啟心跳並設定速度之前，輪子不會轉動。

| 鍵 | 功能 |
|---|---|
| ↑ ↓ | 選擇輪子 |
| `b` | 心跳開 / 關（開啟時先送電流 0，並送出加減速設定） |
| ← → | 速度減 / 加一個步距（rad/s，需要心跳） |
| `[` `]` | 步距減半 / 加倍 |
| `0` | 速度 0，依 `--decel` 減速 |
| 空白鍵 | 所有輪子電流 0（自由滑行）並停止心跳 |
| `z` | 將目前位置設為 0 |
| `g` | 解除速度保護 |
| `r` | 查詢所有項目 |
| `s` | 重新掃描 |
| `q` | 離開（停止所有輪子與心跳） |

`tools/oid_wheel.py` 直接執行時會掃描匯流排並查詢每個驅動器的狀態（唯讀）。

## 注意

- 電流 0 時輪子會自由滑行，不是煞車。
- 煞車與快速減速會回生，實驗用電源無法吸收，`decel` 不宜過大。
- 驅動器的 CAN ID、心跳逾時以 U-FOC 設定（僅能在 Windows 執行）。
