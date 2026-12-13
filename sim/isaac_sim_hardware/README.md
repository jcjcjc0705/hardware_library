# isaac_sim_hardware

Isaac Sim 後端：取代實機的 plugin，controller、topic 與功能程式都不變。Isaac Sim 在 host 上以自己的 Python 執行，不在機器人 image 裡。Isaac 的場景只做兩件事：每個物理步發出關節和感測器的狀態，再把外面算好的扭矩施加上去。MIT 控制、馬達模型、光達的格式都在這個 package 的節點裡算。

## 資料流

| Topic | 發 → 收 | 內容 |
|---|---|---|
| `<prefix>/joint_command` | `IsaacSimSystem` → `motor_model_node` | `position` = q*、`velocity` = q̇*、`effort` = 前饋扭矩；每個控制週期一筆，時間戳是這個週期讀的那一步 |
| `<prefix>/joint_gains` | `IsaacSimSystem` → `motor_model_node` | `position` = kp、`velocity` = kd、`effort` = 扭矩上限（N·m）；跟 `joint_command` 一起送，時間戳一樣 |
| `<prefix>/joint_states` | Isaac → `motor_model_node` | 每個物理步：所有關節的位置、速度，時間戳是模擬時間 |
| `<prefix>/step_command` | `motor_model_node` → Isaac 的等指令節點 | 同一步的回覆：`[k, 扭矩…, 阻尼…]`，k = 狀態的時間戳 × 200，關節順序同 `joint_states` |
| `<prefix>/motor_states` | `motor_model_node` → `IsaacSimSystem` | 每個物理步：每個關節的角度、速度（Isaac 的）、馬達這一步輸出的扭矩；夾爪馬達的角度、速度。時間戳是那一步的模擬時間 |
| `<prefix>/imu` | Isaac → `IsaacSimImu` | 每個物理步，frame `imu_link` |
| `<prefix>/<光達>/scan` | Isaac → `lidar_relay_node` | 見〈光達〉 |

場景的等指令節點：每個物理步之前，等 `step_command` 裡對應前一筆狀態的回覆，把扭矩和阻尼寫進關節，才讓 PhysX 走這一步。電腦跟不上時整個模擬變慢，不會跳過指令或狀態。

## 控制週期跟著物理步

controller_manager 照模擬時間跑，跟實機照自己的時鐘跑一樣，不受 Isaac 一幀算幾步、跑幾倍速影響：

1. 模擬時間每 1/`update_rate` 秒是一個控制週期（100 Hz、200 Hz 的物理步：每 2 步）。
2. 每個週期的第一個 `read()`（component 寫完上個週期的命令後的第一個）等那一段的第一步的 `motor_states`，所有 component 都讀那一步的狀態，IMU 也取同一步的。
3. bridge node 設了 `wait_for_commands` 時，接著等外面的命令（見下面），controller 才跑。
4. controller 算出的命令蓋上那一步的時間戳送出。
5. `motor_model_node` 從那一步加 `control_delay_steps` 的那一步開始用這份命令。命令還沒到，就先不回覆等指令節點，等它到。

- controller_manager 的設定：
  - `hardware_synchronization.expect_blocking_read_write: true`：週期之間不睡，節奏由 `read()` 等物理步決定。
  - `overruns.print_warnings: false`，`diagnostics.threshold` 裡 controller_manager、controllers、hardware_components 的 `periodicity` 和 hardware_components 的 `execution_time` 放寬：Isaac 一幀的幾步一口氣算完、接著畫畫面，週期的電腦時間間隔不固定（一幀裡隔 1–2 ms，畫畫面時隔幾十 ms），`read()` 的時間主要在等物理步和命令。不放寬的話會一直報 overrun 和 bad periodicity。
  - 啟動時硬體還沒載入的那段，週期不會等，controller_manager 會印一次 `Last control cycle was shorter than the minimum cycle time…`。硬體啟用後就不會再出現。
- `control_delay_steps` 預設 2（一個週期），跟實機一樣：每個週期讀到的是馬達對前一個週期那筆指令的回覆，新指令在同一個週期送出、馬達一收到就用，從量到狀態到指令生效約 10 ms。
- 外面照 stack 的 `joint_states` 算命令的程式：Isaac 一幀的幾步一口氣算完時，下一個週期在電腦時間上只隔 1–2 ms，實機上隔 1/`update_rate` 秒。`wait_for_commands` 列的是每收到一筆命令就發一筆的通知 topic（`mit_controller` 開 `notify_commands` 時的 `~/command_received`）。每個週期在 controller 跑之前，等每個最近 0.5 s 發過通知的 topic 在上個週期的 controller 跑完之後再來一筆，最多等到上個週期拿到物理步後 1/`update_rate` 秒（電腦時間）：程式在實機上也只有這麼久。
  - 週期的狀態等完才送出，所以命令不會比實機早一個週期用上；趕上下一個週期時，從狀態到生效是 4 步。
  - 停止發通知的程式（停了，或關掉 `notify_commands`）0.5 s 後就不等。
  - 要固定延遲、跟程式算多久無關，就用〈馬達模型節點〉的 `step_policy`。
- Isaac 停住（Stop、Pause）時，每 `step_wait`（0.5 s）跑一個週期，用最後那一步，controller 照樣能切換、逾時。
- controller_manager 的 `time`、`period` 仍是電腦時間：stack 的 `joint_states`、IMU 的時間戳是電腦時間，頻率跟著模擬的倍速（0.5 倍時 50 Hz）。

## IsaacSimSystem

同一個 process 裡的所有 component（實機上每條 CAN 匯流排一個）共用一個 bridge node `isaac_sim_bridge`，把所有關節合併成一筆訊息：`motor_model_node` 只用每個 topic 最新的一筆，各 component 分開發會互相蓋掉。

- **讀狀態：** `read()` 用這個週期那一步的 `motor_states`（〈控制週期跟著物理步〉）。`effort` 是馬達模型算出、這一步施加的扭矩。Isaac 在 `joint_states` 裡的 effort 只有平均值跟施加的扭矩一樣，關節加速時不一樣，所以不用。
- **送指令：** 每個控制週期，所有啟用中的 component 都 `write()` 完就送一筆 `joint_command` 和 `joint_gains`，跟實機每個週期都把指令送到馬達一樣。某個 component 那個週期沒寫，就在下個週期開始時補送。deactivate 時立刻送出失能的指令。

`<hardware>` 參數：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `topic_prefix` | `/isaac` | topic 的前綴。不要用空的：`/joint_states` 會和 `joint_state_broadcaster` 撞名 |
| `state_timeout` | `1.0` | 超過幾秒沒收到 `motor_states` 就警告（只警告，不停用）；0 關閉 |
| `step_wait` | `0.5` | 一個週期最多等物理步幾秒（Isaac 停住時），之後用最後那一步跑 |
| `velocity_kd` | `1.0` | 只有 `velocity` command 的關節（輪子）送出的 kd；輪子模型用自己的增益 |
| `position_kp`、`position_kd` | `20`、`1` | 有 `position` 但沒有 `kp`/`kd` command 的關節送出的增益 |
| `default_effort_limit` | `100` | URDF 沒有 `<limit effort>` 的關節的扭矩上限 |

`<joint>`（選填）：`kp`、`kd`、`effort_limit` 覆蓋上面的值。`oid_wheel_joint` macro 的 `effort_limit` 參數會產生這個 `<param>`。xacro：`urdf/isaac_sim.xacro` 的 `isaac_sim_hardware` macro。

bridge node（`isaac_sim_bridge`）的 ROS 參數，用 controller_manager 的參數檔給（`/**/isaac_sim_bridge: ros__parameters: …`）；相對的 topic 名稱照 bridge node 的 namespace，跟 controller_manager 一樣：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `wait_for_commands` | `[]` | 每個控制週期在 controller 跑之前等的通知 topic（`std_msgs/UInt64`，〈控制週期跟著物理步〉）。有設時每 20 s 在 log 印一行：幾個週期等了、平均和最久等多久、幾次等到上限 |

Interface：
- command：`position`、`velocity`、`effort`、`kp`、`kd` 的任意子集。有 `kp`/`kd` 的關節由 controller 給增益（`mit_controller`）；沒有的用上表的預設值。
- state：`position`、`velocity`、`effort` 來自 `motor_states`；其他宣告的 state（`temperature`、`voltage`、`error`…）一律 0。

行為：
- **activate：** 指令尚未寫入（NaN）時，目標 = 目前位置、預設增益。`mit_controller` 啟動後立刻送阻尼（kp 0、kd 1），和實機一樣：沒有指令就不出力，模擬裡的機器人會垮下來。站姿由功能層送指令維持。
- **deactivate：** kp、kd、扭矩都歸零，等同失能的馬達。
- URDF 的 `<transmission>` 不套用：Isaac 的關節就是 URDF 的關節。

## 馬達模型節點（`scripts/motor_model_node.py`）

模擬裡的「馬達」。每個物理步一次：讀 Isaac 的 `joint_states`，用 controller 的 MIT 指令（兩次指令之間維持前一筆，跟實機的驅動器一樣）算出每個關節的扭矩和阻尼，回覆到 `step_command`，同時發出 `motor_states`。

- **DM 關節：**
  1. 把關節端的指令換到馬達端：q*、q̇* 乘 r，kp、kd 除以 r²，τ_ff 除以 r。
  2. 跑該關節的馬達模型包（`model.onnx`，onnxruntime），加上包裡記錄的延遲。理想 MIT 和量測出的馬達模型都走這裡，`config` 的 `motors:` 選哪一包。
  3. 輸出的扭矩乘 r，換回關節端。
- **輪子：** 用設定檔的響應模型：延遲、加速斜坡、速度迴路，扭矩截在 `torque_limit`。扭矩只在這個節點限：PhysX 的關節力上限只管 drive（阻尼），不會限制等指令節點寫進去的扭矩。
- **夾爪（設定檔的 `grippers`）：** 位置模式的步進馬達轉螺桿，螺帽經連桿帶手指。機器人指令的是馬達角度（`command` 那個關節，場景裡沒有）；場景裡有的是手指（`fingers`，第一根有 drive，其他用 mimic 跟著）。目標晚 `delay` 秒到、限制在 `open`–`closed`；馬達以 `speed` 轉過去，前提是手指跟得上：每根手指用彈簧（`kp`、`kd`，kd 走阻尼那一欄）拉向連桿表（`linkage`：馬達 rad → 手指 rad）算出的角度，最多 `torque_limit`；手指要更大的力才跟得上時馬達停住（實機夾到東西也是停住、目標不變，東西拿開再繼續）。馬達的角度、速度放在 `motor_states`，用 `command` 的關節名稱（effort 0）。場景裡沒有手指時，馬達空轉。
- **controller 的指令：** 第 k 步用時間戳在 k − `control_delay_steps` 之前最新的那個週期的指令。收到第一筆後，輪到要換新指令的那一步，指令還沒到就先不回覆等指令節點，到了才回覆，最多等 `control_wait`（0.03 s），沒到就沿用上一筆。連續 3 個週期沒到（stack 停了或太慢）就不再等，用收到的最新一筆，指令回來後再開始等。
- **沒有指令的關節**，以及超過 0.5 s 沒有指令時的所有關節：扭矩 0，加上設定檔的阻尼。
- **跟著物理步跑的 policy**：policy 把第 k 步的指令發到 `<prefix>/step_policy`（`[k, 每幾步, q*…, q̇*…, kp…, kd…, τ_ff…]`，照 `joint_states` 的順序，沒控制的關節是 NaN，輪子的轉速在 q̇*）。收到第一筆後，輪到要套用新指令的那一步（k 加上 `policy_delay_steps`），指令還沒到就先不回覆等指令節點，到了才回覆；那份指令從這一步起取代 controller 的指令。最多等 `policy_wait`（0.03 s），沒到就沿用上一筆；收到 `[k, 0]`，或連續 3 次沒收到，就退回 controller 的指令。節點是單執行緒的：指令沒到就先不回覆，不在 callback 裡等（多執行緒的 executor 會讓等指令節點掉到 0.6 倍速）。
- **Stop 再 Play：** 狀態的時間戳變小，當成新的一輪：模型的內部狀態、延遲佇列、controller 和 policy 的指令都清掉。上一輪的時間戳（比這一輪回覆過的步還新）的指令不收。

參數：
- `config`：哪個關節用哪個模型包、減速比、輪子和夾爪的模型（YAML）。
- `models`：模型包的資料夾，在 container 裡是 `/models`。
- `prefix`：topic 前綴，預設 `/isaac`。
- `control_rate`：controller_manager 的 `update_rate`（Hz），預設 100。bringup 照它的 `update_rate` 給。
- `control_delay_steps`：controller 讀第 k 步算出的指令，從第 k + 這個數字步開始作用，至少 1。預設取 `config` 裡的 `control_delay_steps`，沒有就是一個週期。
- `control_wait`：等 controller 的指令最多幾秒，預設 0.03（等指令節點最多等 0.05）。
- `policy_wait`：等跟著物理步跑的 policy 最多幾秒，預設 0.03。
- `policy_delay_steps`：policy 用第 k 步算出的指令，從第 k + 這個數字步開始作用。預設取 `config` 裡的 `policy_delay_steps`，沒有就是 0。填量到的控制迴路延遲（從量到狀態到指令生效）；馬達本身的延遲在模型包裡。

公告：在 `<prefix>/models`（`std_msgs/String`，JSON，latched）公告自己在跑什麼：每個模型包的名稱、種類、建立時間、延遲、`model.onnx` 和 `package.json` 的 sha256、對應的關節和減速比，輪子、夾爪模型的參數，`config` 的路徑和 sha256，`policy_delay_steps`、`control_rate`、`control_delay_steps`。`experiment_recorder` 把它寫進錄製的 `experiment.json`。

需要 onnxruntime（pip，沒有 rosdep key）。

## IMU（`isaac_sim_hardware/IsaacSimImu`）

1. 場景的 IMU 感測器每個物理步發一筆 `sensor_msgs/Imu` 到 `<prefix>/imu`，frame `imu_link`，時間戳是模擬時間。
2. `IsaacSimImu`（ros2_control `SensorInterface`）每個週期取跟關節同一步的那筆（時間戳一樣；還沒到最多等 10 ms，沒有就用那一步之前最新的），放進 IMU 的 state interface（`orientation.x/y/z/w`、`angular_velocity.x/y/z`、`linear_acceleration.x/y/z`，跟 `imu_sensor_broadcaster` 的名稱一樣）。
3. `imu_sensor_broadcaster` 每個 controller_manager 週期發成 `<namespace>/imu`（frame `imu_link`），跟實機的 IMU 驅動走同一條路。

`<hardware>` 參數：`topic_prefix`（`/isaac`）、`state_timeout`（1.0 s）、`step_wait`（同 `IsaacSimSystem`）。超過 `state_timeout` 沒收到 IMU（Isaac 停了或沒在跑）時，值一律是 NaN，不會看起來像靜止站著。Isaac 開著視窗、有人在操作時，一幀可能要零點幾秒，這段時間模擬時間也停著，所以上一筆仍然有效，不算逾時。xacro：`isaac_sim.xacro` 的 `isaac_sim_imu_hardware` macro。

## 光達（`scripts/lidar_relay_node.py`）

把 Isaac 的 `<prefix>/<光達>/scan` 轉發成 `<namespace>/<光達>/scan`（frame `<光達>`），內容跟實機的 `ydlidar_ros2_driver` 一樣：

- **沒有回波的光束：** Isaac 給 −1，實機給 0.0。非有限值、超出 [`range_min`, `range_max`] 的距離都改成 0.0，強度也改成 0.0。
- **整圈都沒有回波：** Isaac 不發（它要有回波才知道一圈結束了），實機照樣發一筆全 0。這個節點用 `<prefix>/imu` 的時間戳當模擬時鐘，下一圈晚了半圈還沒來，就補發一筆全 0，時間戳接在前一圈後面一圈。Isaac 要先連續發過兩圈（量到一圈多長）才開始補。

QoS：訂閱 Isaac 的掃描用 reliable（Isaac 的發布端是 reliable，進來的不會掉）；發出去跟實機的驅動一樣用 `SensorDataQoS`（best effort）。

參數：`prefix`（`/isaac`）、`lidars`（光達的名稱，topic 和 frame 都用它；預設沒有）。

## 執行

1. Isaac：開場景，按 Play。場景的 graph 裡有 ScriptNode（等指令節點）時，Isaac 開檔會跳出「ScriptNode Warning」，要按 **Yes**：按之前所有 graph 都停用，每次開 Isaac 都會問。
2. 機器人的 bringup 用這個 plugin 啟動 ros2_control（controller_manager 照〈控制週期跟著物理步〉設定），旁邊跑 `motor_model_node.py` 和 `lidar_relay_node.py`。

兩邊要在同一個 ROS domain，`topic_prefix`、`prefix` 要跟場景的 topic 一樣。
