# damiao_hardware

達妙（DM）關節馬達的 ros2_control SystemInterface：`damiao_hardware/DamiaoSystem`，MIT 模式，可接任何 `hw_transport` 開發板。已於 DM-J10010-2EC（韌體 sub_ver 52）驗證。

## 參數

`<hardware>`：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `transport` | 必填 | 開發板的 transport plugin，例如 `dm_usb2can/Usb2Can` |
| `port` | 必填 | 開發板的 port，例如 `/dev/ttyACM0` |
| `transport.<名稱>` | | 傳給 transport 的參數 |
| `feedback_timeout` | `1.0` | 某顆馬達超過此秒數沒有回授時，`read()` 回傳 ERROR。達妙 USB2CAN 流量大時，回授會一批批延遲才送到：一個轉接器上 4 顆 DM 加一個夾爪時每秒好幾次 40–60 ms，偶爾超過 100 ms（2026-12-01 實測，跟 CAN 線、USB 孔無關），0.1 s 會誤判成斷線 |
| `current_loop_bandwidth` | 不檢查 | 每顆馬達應有的電流環頻寬（暫存器 I_BW，0x18，100–10000），例如 `2000`。configure 時讀取，不同就寫入 RAM（不存 flash）並發出警告；寫不進去就 configure 失敗 |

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

- **configure**：對每顆馬達讀暫存器，確認 Master ID 與 URDF 一致、控制模式為 MIT，並讀取 PMAX/VMAX/TMAX（所有 MIT 數值依此換算）。`TIMEOUT` 為 0 時發出警告。有設 `current_loop_bandwidth` 時，I_BW 不同的馬達先失能，再把值寫入 RAM 並讀回確認。
- **activate**：確認沒有故障；比對驅動器內部位置與回授位置，內部位置超出 ±PMAX 時拒絕啟動（此時 kp > 0 的目標會差 2×PMAX 的整數倍，馬達會全力拉扯）；清除殘留的指令後使能，並確認每顆都已使能。
- **write**：每顆馬達送一幀 MIT 指令。尚未有 controller 寫入指令（NaN）時送零增益、零扭矩的被動指令。執行中內部位置離開 ±PMAX 時，kp 強制為 0。
- **read**：回授逾時、馬達回報故障或自行失能時回傳 ERROR，controller_manager 隨即停用此 component 及使用它的 controller。
- **deactivate / shutdown / error**：失能所有馬達。

## 除錯工具

`dm_tui.py` 直接跟馬達通訊，用來讀寫暫存器、清故障、設零點，要先讓 ros2_control 放開 port。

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

## 量測工具

`ros2 run damiao_hardware dm_bench.py --port <port> <測試> ...`：直接接 CAN 轉接器，每 1 ms 對一顆馬達送一幀（MIT 指令，或不下指令的狀態查詢），位置、速度、回授扭矩都是 1 kHz，比 ros2_control 的迴圈細。`numpy` 之外不需要 ROS，也可以在主機上用 `python3 tools/dm_bench.py` 執行（要 `pyserial`；`--plot` 要 `matplotlib`）。port 要先空出來，跟 `dm_tui.py` 一樣。

| 測試 | 做法 | 得到 |
|---|---|---|
| `bus --ids 1,2,3,4 [--gripper 5] [--seconds 60]` | 100 Hz，每顆 MIT 指令（起點附近 ±0.2 rad、0.5 Hz），可以加查詢 WHEELTEC 夾爪 | 每個裝置每週期有沒有回覆、最長空窗：終端電阻和接線的檢查 |
| `ringdown --id N` | 目標步階、kd 很小；MIT 用 100 Hz 或 1 kHz，三種步階 | 振盪時驅動器給的剛性 ÷ kp、從指令看的慣量（kp / ω²）、回授扭矩對 MIT 公式的比例和延遲 |
| `pulse --id N` | kp = kd = 0 的前饋扭矩，先 +P 再 −P | 從指令看的慣量 J = 2P / (a1 − a2)（摩擦抵掉）、摩擦 |
| `hold --id N` | 小於靜摩擦的前饋扭矩維持 1.5 s，轉子不動 | 回授扭矩多久到要求值 |
| `analyze <csv> [--plot]` | | 重新分析一份紀錄 |

- 馬達型號由極對數判斷（21：DM-J10010，14：DM-J4310），決定增益、步階和扭矩；參數在檔案開頭的 `PROFILES`。速度上限照 24 V 的空載極速訂，48 V 時用 `--speed-limit` 放寬。
- `--current-loop-bandwidth B`：測試時 I_BW 暫時是 B（只寫 RAM），結束後寫回原值。
- 馬達會在起點附近轉幾十分之一圈（ringdown 最多約兩倍步階）。超出行程、超過速度、故障、溫度到 60 °C 就失能並結束；任何結束方式都會失能。
- 紀錄寫在 `--out`（預設目前目錄）：`<時間>_<測試>_id<N>.csv`（每一幀送出和收到的）、`.json`（計畫、暫存器、結果），結束時印出分析。
- 在 DM-J10010-2EC、DM-J4310-2EC（24 V、空載）上量到的：轉子加速時驅動器少給扭矩（電流環沒補反電動勢），從指令看的慣量是驅動器辨識值的 1.75 倍（I_BW 1000）或 1.35 倍（2000）；振盪的剛性是 kp 除以同一個倍數；靜止時照指令給；回授扭矩比實際扭矩晚約 10 ms。

## 注意

- 馬達的 `TIMEOUT`（暫存器 0x09，單位 50 µs）為 0 時，通訊中斷保護關閉：程式被強制結束後，馬達會維持使能並持續執行最後一筆指令。以 DMTool 設定並存入 flash。
- CAN ID、Master ID、控制模式、`TIMEOUT`、I_BW 以 DMTool 或 `dm_motor.py` 設定。
- 電流環（I_BW）沒有補償反電動勢：轉子加速時驅動器給的扭矩比指令少，從指令看等於慣量變大，大約與 I_BW 成反比（出廠 1000 時約為驅動器辨識值的 1.75 倍，2000 時約 1.35 倍；DM-J10010-2EC、DM-J4310-2EC 在 24 V 空載下實測）。
