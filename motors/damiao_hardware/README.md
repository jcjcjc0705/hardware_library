# damiao_hardware

達妙（DM）關節馬達的 ros2_control SystemInterface：`damiao_hardware/DamiaoSystem`，MIT 模式，可接任何 `hw_transport` 開發板。已於 DM-J10010-2EC（韌體 sub_ver 52）驗證。

## 參數

`<hardware>`：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `transport` | 必填 | 開發板的 transport plugin，例如 `dm_usb2can/Usb2Can` |
| `port` | 必填 | 開發板的 port，例如 `/dev/can_lf` |
| `transport.<名稱>` | | 傳給 transport 的參數 |
| `feedback_timeout` | `0.1` | 某顆馬達超過此秒數沒有回授時，`read()` 回傳 ERROR |

`<joint>`：

| 參數 | 說明 |
|---|---|
| `can_id` | 馬達的 CAN ID（ESC_ID），建議 1–15 |
| `master_id` | 馬達的 Master ID（MST_ID），回授從此 ID 送出，不可為 0 |

## Interface

| | 名稱 |
|---|---|
| command | `position`、`velocity`、`effort`、`kp`、`kd`（可只宣告其中一部分） |
| state | `position`、`velocity`、`effort`、`temperature`（線圈）、`temperature_driver`（MOS）、`error`（0 正常，否則為馬達的 ERR 碼） |

關節端 SI 單位。關節上的 `transmission_interface/SimpleTransmission`（`mechanical_reduction`、`offset`）會套用。`urdf/damiao.xacro` 提供 `damiao_hardware` 與 `damiao_joint` 兩個 macro。

## 行為

- **configure**：對每顆馬達讀暫存器，確認 Master ID 與 URDF 一致、控制模式為 MIT，並讀取 PMAX/VMAX/TMAX（所有 MIT 數值依此換算）。`TIMEOUT` 為 0 時發出警告。
- **activate**：確認沒有故障；比對驅動器內部位置與回授位置，內部位置超出 ±PMAX 時拒絕啟動（此時 kp > 0 的目標會差 2×PMAX 的整數倍，馬達會全力拉扯）；清除殘留的指令後使能，並確認每顆都已使能。
- **write**：每顆馬達送一幀 MIT 指令。尚未有 controller 寫入指令（NaN）時送零增益、零扭矩的被動指令。執行中內部位置離開 ±PMAX 時，kp 強制為 0。
- **read**：回授逾時、馬達回報故障或自行失能時回傳 ERROR，controller_manager 隨即停用此 component 及使用它的 controller。
- **deactivate / shutdown / error**：失能所有馬達。

## 除錯工具

`ros2 run damiao_hardware dm_tui.py --port <port> [--ids 2,3] [--kp 10] [--kd 1]`：終端介面，建立於 `tools/dm_motor.py`。使用前須讓 ros2_control 釋放該 port（見 hardware_library 的 README）。

每顆馬達一開始為 monitor：每秒請求 10 次狀態，不送任何控制指令。

| 鍵 | 功能 |
|---|---|
| ↑ ↓ | 選擇馬達 |
| `e` / `d` | 使能（free：零扭矩）/ 失能 |
| 空白鍵 | 失能所有馬達 |
| `h` | 保持在目前位置（MIT，kp / kd） |
| ← → | 目標位置減 / 加一個步距（目標最多領先量測位置 0.5 rad） |
| `[` `]` | 步距減半 / 加倍 |
| `k` `K` | kp 減小 / 增大（上限 100） |
| `f` | 回到零扭矩 |
| `c` | 清除故障 |
| `p` | 讀取所有暫存器 |
| `z` | 將目前位置設為零點（需先失能並確認；只寫入 RAM） |
| `s` | 重新掃描 |
| `q` | 離開（失能所有馬達） |

內部位置超出 ±PMAX 時，kp > 0 的保持與移動會被拒絕。`tools/dm_motor.py` 直接執行時會掃描匯流排並讀取每顆馬達的設定（唯讀）。

## 注意

- 馬達的 `TIMEOUT`（暫存器 0x09，單位 50 µs）為 0 時，通訊中斷保護關閉：程式被強制結束後，馬達會維持使能並持續執行最後一筆指令。以 DMTool 設定並存入 flash。
- CAN ID、Master ID、控制模式、`TIMEOUT` 以 DMTool 或 `dm_motor.py` 設定。
