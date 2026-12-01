# isaac_sim_hardware

Isaac Sim 後端：`hardware:=isaac` 時取代實機的 plugin，controller、topic 與功能程式都不變。`isaac_sim_hardware/IsaacSimSystem`（ros2_control SystemInterface）透過 ROS 2 topic 和 Isaac Sim 的 ROS 2 graph 溝通；Isaac Sim 本身在 host 上以自己的 Python 執行，不在機器人 image 裡。

## 運作方式

同一個 process 裡的所有 component（實機上每肢一個）共用一個 bridge node `isaac_sim_bridge`，把所有關節合併成一筆訊息。Isaac 的 `ROS2SubscribeJointState` 每個 tick 只取一筆訊息，各 component 分開發會互相蓋掉。

| Topic（`sensor_msgs/JointState`） | 方向 | 內容 |
|---|---|---|
| `<prefix>/joint_command` | → Isaac | `position` = q*、`velocity` = q̇*、`effort` = 前饋扭矩，固定頻率 `publish_rate` |
| `<prefix>/joint_gains` | → Isaac | `position` = kp、`velocity` = kd、`effort` = 扭矩上限（N·m）；有變才送，另外每秒重送一次 |
| `<prefix>/joint_states` | ← Isaac | `position`、`velocity`、`effort` |

Isaac 那邊要有的 graph（test_six_leg 的 `build_test04_usd.py` + `setup_mit_drive.py` 建的）：`ROS2SubscribeJointState` → `ArticulationController`（位置、速度、扭矩目標），`SubscriberJointGains` → `MitGains` script node（把 kp / kd / 上限寫進 PhysX drive 的 stiffness / damping / max force），`ROS2PublishJointState`。MIT 的 PD 在 PhysX drive 裡算：τ = kp(q* − q) + kd(q̇* − q̇) + τ_ff，截在上限。

## 馬達模型節點（`scripts/motor_model_node.py`）

搭配有等指令節點的場景（six_leg 的 `scene_gate.usda`）用的「馬達」。MIT 的 PD 不在 PhysX drive 裡算，改成在這個節點裡算：每個物理步一次，算出扭矩和阻尼。

| Topic | 方向 | 內容 |
|---|---|---|
| `<prefix>/step_names` | ← Isaac | 關節順序，JSON，latched |
| `<prefix>/step_state` | ← Isaac | 每個物理步之前：`[k, t, q…, q̇…, 機身位置、四元數、線速度和角速度]` |
| `<prefix>/step_command` | → Isaac | 回覆同一步：`[k, 扭矩…, 阻尼…]` |
| `<prefix>/joint_command`、`joint_gains` | ← 本 plugin | 最新的 MIT 指令。兩次指令之間維持前一筆，跟實機的驅動器一樣 |

每一步的計算：
- **DM 關節：**
  1. 把關節端的指令換到馬達端：q*、q̇* 乘 r，kp、kd 除以 r²，τ_ff 除以 r。
  2. 跑該關節的馬達模型包（`model.onnx`，onnxruntime），加上包裡記錄的延遲。
  3. 輸出的扭矩乘 r，換回關節端。
- **輪子：** 用設定檔的響應模型：延遲、加速斜坡、速度迴路，扭矩截在 `torque_limit`。扭矩只在這個節點限：PhysX 的關節力上限只管 drive（阻尼），不會限制 gate 寫進去的扭矩。
- **沒有指令的關節**，以及超過 0.5 s 沒有指令時的所有關節：扭矩 0，加上設定檔的阻尼。
- **用即時場景時**（沒有等指令節點）沒有 `step_state`，這個節點什麼也不做。
- **跟著物理步跑的 policy**（`policy_runner` 的 `clock:=steps`）：policy 把第 k 步的指令發到 `<prefix>/step_policy`（`[k, 每幾步, q*…, q̇*…, kp…, kd…, τ_ff…]`，照 `step_names` 的順序，沒控制的關節是 NaN，輪子的轉速在 q̇*）。收到第一筆後，輪到要套用新指令的那一步（k 加上 `policy_delay_steps`），指令還沒到就先不回覆等指令節點，到了才回覆；那份指令從這一步起取代 controller 的指令。最多等 `policy_wait`（0.03 s），沒到就沿用上一筆；收到 `[k, 0]`，或連續 3 次沒收到，就退回 controller 的指令。節點是單執行緒的：指令沒到就先不回覆，不在 callback 裡等（多執行緒的 executor 會讓等指令節點掉到 0.6 倍速）。

參數：
- `config`：哪個關節用哪個模型包、減速比、輪子的模型。six_leg 用的是 `robot/config/actuators.yaml`。
- `models`：模型包的資料夾，在 container 裡是 `/models`。
- `prefix`：topic 前綴，預設 `/isaac`。

公告：兩個模型節點都在 `<prefix>/models`（`std_msgs/String`，JSON，latched）公告自己在跑什麼。馬達模型節點：每個模型包的名稱、種類、建立時間、延遲、`model.onnx` 和 `package.json` 的 sha256、對應的關節和減速比，輪子模型的參數，`actuators.yaml` 的路徑和 sha256，`policy_delay_steps`。IMU 模型節點：每幾步一筆、frame、重力、雜訊（目前沒有）。`experiment_recorder` 把它們寫進錄製的 `experiment.json`。
- `policy_wait`：等跟著物理步跑的 policy 最多幾秒，預設 0.03（等指令節點最多等 0.05）。
- `policy_delay_steps`：policy 用第 k 步算出的指令，從第 k + 這個數字步開始作用。預設取 `config`（actuators.yaml）裡的 `policy_delay_steps`，沒有就是 0。six_leg 的實測值是 4（20 ms：從量到狀態到指令生效）；馬達本身的延遲在模型包裡。

six_leg 的 bringup 在 `hardware:=isaac` 時一起啟動它。需要 onnxruntime，從 pip 裝在機器人 image。

## IMU（`scripts/imu_model_node.py`、`isaac_sim_hardware/IsaacSimImu`）

同樣搭配 `scene_gate.usda`。IMU 不經過 Isaac 的 ROS graph（那邊每個 frame 才發一次），改由等指令節點每步送出的機身狀態算出來，跟物理步同步：

1. `imu_model_node.py` 讀 `<prefix>/step_state` 尾端的機身姿態和速度（世界座標），每 `every` 步（預設 2，100 Hz）發一筆 `sensor_msgs/Imu` 到 `<prefix>/imu`，時間戳是模擬時間：
   - `orientation`：機身姿態。
   - `angular_velocity`：機身的角速度，轉成機身座標。
   - `linear_acceleration`：比力，Rᵀ(dv/dt − g)，dv/dt 取最近一步的速度差。正立靜止時是 (0, 0, +9.81)。
   - IMU 假設在機身原點（`base_link`），軸跟機身一致。CMP10A 的雜訊、偏差、延遲量好之後加在這個節點，跟馬達模型一樣在 Isaac 外面。
2. `IsaacSimImu`（ros2_control `SensorInterface`）把最新一筆放進 IMU 的 state interface（`orientation.x/y/z/w`、`angular_velocity.x/y/z`、`linear_acceleration.x/y/z`，跟 `imu_sensor_broadcaster` 的名稱一樣）。
3. stack 的 `imu_sensor_broadcaster` 每個 controller_manager 週期發成 `<namespace>/imu`，跟實機的 IMU 驅動（`hardware/sensors/cmp10a_imu_hardware`）之後走同一條路。

`IsaacSimImu` 的 `<hardware>` 參數：`topic_prefix`（`/isaac`）、`state_timeout`（0.2 s）。超過 `state_timeout` 沒收到 IMU（Isaac 暫停，或用的是沒有等指令節點的即時場景）時，值一律是 NaN，不會看起來像靜止站著；`policy_runner` 把 NaN 當成沒有 IMU。xacro：`isaac_sim.xacro` 的 `isaac_sim_imu_hardware` macro。

## 參數

`<hardware>`：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `topic_prefix` | `/isaac` | 三個 topic 的前綴。不要用空的：Isaac 發的 `/joint_states` 會和 `joint_state_broadcaster` 撞名 |
| `publish_rate` | `50` | 指令發布頻率（Hz）。不要高於 Isaac 的 tick 頻率，否則訂閱端的佇列會落後 |
| `state_timeout` | `1.0` | 超過幾秒沒收到 Isaac 的狀態就警告（只警告，不停用）；0 關閉 |
| `velocity_kd` | `1.0` | 只有 `velocity` command 的關節（輪子）用的 drive damping |
| `position_kp`、`position_kd` | `20`、`1` | 有 `position` 但沒有 `kp`/`kd` command 的關節用的 drive 增益 |
| `default_effort_limit` | `100` | URDF 沒有 `<limit effort>` 的關節的扭矩上限 |

`<joint>`（選填）：`kp`、`kd`、`effort_limit` 覆蓋上面的值。`oid_wheel_joint` macro 的 `effort_limit` 參數會產生這個 `<param>`。

## Interface

- command：`position`、`velocity`、`effort`、`kp`、`kd` 的任意子集。有 `kp`/`kd` 的關節由 controller 給增益（`mit_controller`）；沒有的用上表的預設值。
- state：`position`、`velocity`、`effort` 來自 Isaac；其他宣告的 state（`temperature`、`voltage`、`error`…）一律 0。

## 行為

- **activate：** 指令尚未寫入（NaN）時，目標 = 目前位置、預設增益，關節原地保持。`mit_controller` 啟動後立刻送阻尼（kp 0、kd 1），和實機一樣：沒有指令就不出力，模擬裡的機器人會垮下來。站姿由功能層送指令維持。
- **deactivate：** kp、kd、扭矩都歸零，等同失能的馬達。
- URDF 的 `<transmission>` 不套用：Isaac 的關節就是 URDF 的關節。

## 執行

Isaac 那邊用 `six_leg_robot/sim_isaac/run_isaac.sh` 啟動（開 USD、把 graph 的 topic 加上前綴、設 domain、按 Play）；機器人那邊 `HARDWARE=isaac docker compose up -d robot`。兩邊在同一台電腦、同一個 ROS domain。
