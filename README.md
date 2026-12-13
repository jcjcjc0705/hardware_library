# hardware_library

硬體資料夾的母版。每個資料夾是一個獨立的 ROS 2 package（`udev/` 除外），機器人 repo 複製需要的資料夾到 `robot_image/hardware/` 使用。架構與規則見 [ros2_control_image](https://github.com/jcjcjc0705/ros2_control_image)。

```
hardware_library/
├── boards/dm_usb2can/           達妙 USB2CAN（hw_transport::CanBus）
├── boards/mega_hub/             Arduino Mega 2560 當 USB 集線板：任何 UART 原封不動轉送、讀任何類比腳；韌體、
│                                驅動（每個感測器是它自己 package 裡的外掛）、板子的視窗
├── motors/damiao_hardware/      達妙 DM 關節馬達，MIT 模式
├── motors/oid_wheel_hardware/   OIDelec OID-MINI-CAN 輪轂馬達驅動器，速度模式
├── motors/wheeltec_gripper_hardware/  WHEELTEC MS42DC 夾爪，CAN 位置控制
├── sensors/cmp10a_imu_hardware/ Yahboom CMP10A IMU（USB 序列埠），ros2_control；讀寫設定、校正的視窗
├── sensors/realsense_d455/      RealSense D455：realsense2_camera（apt）的設定
├── sensors/ydlidar_tmini_plus/  YDLIDAR T-mini Plus：ydlidar_ros2_driver（從原始碼建）的設定；看掃描、改頻率、
│                                校正方向和被擋住的角度的視窗
├── sensors/sen0581_tof/         DFRobot SEN0581 3D ToF：驅動、看深度圖和改設定的視窗
├── sensors/ublox_max_m10s/      u-blox MAX-M10S GPS：mega_hub 的外掛（NavSatFix）；看定位和衛星訊號的視窗（直接接
│                                或接在集線板的 UART）
├── sensors/gp2y0a02_ir/         GP2Y0A02YK0F 紅外線測距：mega_hub 的外掛（Range）；看電壓、逐顆校正的視窗（經集線板
│                                或任何會印數字的板子）
├── sim/isaac_sim_hardware/      Isaac Sim 後端（hardware:=isaac），透過 Isaac 的 ROS 2 graph；
│                                給有等指令節點的場景用的馬達模型節點、IMU、光達轉送節點
├── udev/                        主機用的工具，不是 ROS package：USB 序列裝置的固定名稱（usb_names.py）、
│                                換 CP210x 的序號（cp210x_serial.py）、ASMedia USB 控制器的省電和重置（asmedia.py）
└── examples/dm_oid_bench/       測試台：兩顆 DM-J10010-2EC + 一個 OID 輪子，同一個 USB2CAN
```

各資料夾的參數、interface 與注意事項見其 README。`mega_hub`、`ublox_max_m10s`、`gp2y0a02_ir` 標著開發中。

## 機器人自己的東西放在外面

這裡的程式和工具不帶任何一台機器人的名稱或設定，裝了同樣硬體的機器人可以直接拿去用：

- **名稱**：port、node、topic、frame 由啟動驅動的人給（launch 的參數）。預設值只是例子（`/dev/ttyUSB0`、`gps0`、`ir0`…）。
- **哪個裝置是哪個**：用 `udev/usb_names.py --dir <機器人> --records <機器人 repo 裡的資料夾>` 固定成 `/dev/<機器人>/<名稱>`，紀錄放在機器人的 repo。各工具的序列埠清單會先列這些名稱（任何 `/dev/<資料夾>/<名稱>` 的 udev link），再列 `/dev/serial/by-id`、`ttyUSB*`、`ttyACM*`。
- **機器人自己的設定**（每顆 LiDAR 的頻率和被擋住的角度、紅外線的校正、相機的序號…）：放在機器人的 repo，啟動驅動時接在這裡的設定檔後面。會寫設定的工具用 `--config` 指定要寫哪個檔案。

## 馬達的 macro

馬達資料夾的 `<name>_hardware` macro 依 `hardware` 的值產生 `<hardware>`：`real` 是該馬達的 plugin，`mock` 是 `mock_components/GenericSystem`，其他值 `X` 會呼叫 macro `X_sim_hardware`，由 `sim/X_sim_hardware/urdf/` 定義；新的模擬器只要加一個 `sim/` 資料夾。

## 在 ros2_control_image 中建置與測試

```bash
docker run -it --rm --network host --ipc host --privileged \
  --cap-add SYS_NICE --ulimit rtprio=99 --ulimit memlock=-1 -v /dev:/dev \
  -v $PWD:/workspaces/src/hardware_library \
  ghcr.io/jcjcjc0705/ros2_control_image:latest
apt-get update && rosdep install --from-paths src --ignore-src -y   # 相依套件（pyserial 等）
r                                                   # 在 container 中建置
ros2 launch dm_oid_bench bench.launch.py            # 實機
ros2 launch dm_oid_bench bench.launch.py hardware:=mock
```

以 Ctrl+C（SIGINT）結束：硬體會依序停用、關閉，DM 失能、輪子停止。以 `docker kill` 或 SIGKILL 結束時沒有機會執行這些步驟，`TIMEOUT` 為 0 的 DM 會維持使能並持續執行最後一筆指令。

`ydlidar_tmini_plus` 的驅動在 Jazzy 沒有 apt 套件，要另外從原始碼建（見它的 README）；`realsense_d455` 的驅動是 apt 套件，rosdep 會裝。

## 個別除錯

每個硬體資料夾的 `tools/` 會安裝進 image，以 `ros2 run` 執行：

| 資料夾 | 終端介面 | 其他 |
|---|---|---|
| `damiao_hardware` | `dm_tui.py` | `dm_motor.py`（函式庫；直接執行為唯讀掃描）、`dm_motor_ui.py`（PyQt6 介面）、`dm_bench.py`（直接接轉接器的 1 kHz 量測） |
| `oid_wheel_hardware` | `oid_tui.py` | `oid_wheel.py`（函式庫；直接執行為唯讀掃描）、`oid_wheel_ui.py`（PyQt6 介面） |
| `wheeltec_gripper_hardware` | `gripper_tui.py` | `gripper.py`（函式庫：夾爪的 USB、CH340 USB 轉 CAN、達妙 USB2CAN） |
| `cmp10a_imu_hardware` | | `cmp10a.py`（函式庫；直接執行為唯讀檢查）、`cmp10a_ui.py`（PyQt6 介面） |
| `ydlidar_tmini_plus` | | `tmini.py`（函式庫；直接執行為唯讀檢查）、`tmini_ui.py`（PyQt6 介面） |
| `sen0581_tof` | | `a010.py`（函式庫；直接執行為檢查）、`a010_ui.py`（PyQt6 介面） |
| `mega_hub` | | `hub.py`（協定；直接執行為檢查）、`mega_ui.py`（PyQt6 介面） |
| `ublox_max_m10s`、`gp2y0a02_ir` | | `gps_ui.py`、`ir_ui.py`（PyQt6 介面；經集線板時用 `mega_hub` 的 `hub.py`） |

終端介面可透過 ssh 或 `docker exec -it` 使用，不需要顯示器。各介面的按鍵見各資料夾的 README。

開發板的 port 由 ros2_control 獨佔開啟。在執行中的機器人 container 裡，除錯某一個 port 上的硬體：

```bash
# 1. 讓 ros2_control 釋放 port：同一個 port 上的每個 component 都要；其他 port 上的硬體照常運作
ros2 control set_hardware_component_state dm_motors unconfigured
ros2 control set_hardware_component_state wheel unconfigured

# 2. 除錯（q 離開時會失能馬達、停止輪子）
ros2 run damiao_hardware dm_tui.py --port /dev/ttyACM0 --ids 2,3
ros2 run oid_wheel_hardware oid_tui.py --port /dev/ttyACM0 --ids 5

# 3. 恢復：重新執行 configure 的檢查與使能
ros2 control set_hardware_component_state dm_motors active
ros2 control set_hardware_component_state wheel active
ros2 control list_controllers      # 若 controller 未啟動：ros2 control switch_controllers --activate <名稱>
```

port 仍被佔用時，工具會回報無法獨佔開啟，可用 `fuser -v <port>` 查看佔用者。不是 ros2_control 的驅動（LiDAR、ToF、Mega）也獨佔開序列埠：先停掉那個驅動。

PyQt6 介面不隨 image 安裝（約增加 450 MB）。需要時在 container 中 `apt-get update && apt-get install -y python3-pyqt6`，並以 `-e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix` 啟動 container（host 上先執行 `xhost +local:`）；或在主機上用有 PyQt6 和 pyserial 的 Python 直接執行 `tools/` 裡的檔案。

## 測試台實測（2 × DM-J10010-2EC + OID 輪子，同一個 USB2CAN）

24 V：

| 控制頻率 | `/joint_states` | 匯流排 送 / 收（幀/秒） | overrun |
|---|---|---|---|
| 100 Hz | 100 Hz | 300 / 283 | 0 |
| 200 Hz | 200 Hz | 500 / 484 | 0 |
| 500 Hz | 500 Hz | 1100 / 1084 | 0 |
| 1000 Hz | 1000 Hz | 2105 / 2088 | 0 |

1000 Hz 時匯流排負載約 55%。DM 以 kp 20、kd 1 從靜止位置緩慢移動 0.3 rad，穩態誤差 0.03–0.07 rad（減速箱靜摩擦約 1.8 N·m）；輪子指令 3 rad/s，量測平均 3.04 rad/s。

48 V 下以 100 Hz 做同樣的測試：DM 停住時誤差 −0.043／−0.030 rad，輪子平均 2.98 rad/s，OID 回報匯流排 47–48 V，沒有故障。DM 空載以 kp 20、kd 4 加速度前饋追梯形軌跡（加減速 30 rad/s²），5／10.47／13／15 rad/s 正反兩個方向都追到，誤差 ≤ 0.04 rad/s；手冊的空載最高轉速是 150 rpm（15.7 rad/s），24 V 時只到約一半。兩顆 DM-J10010-2EC 的過壓保護 OV（暫存器 0x1D）讀到 54 V（手冊建議設定不超過 52 V）、欠壓保護 UV（0x00）15 V；48 V 時離 OV 只有 4–6 V，電供吸收不了回生電流，要慢慢降速，或在電供和馬達之間加 regen clamp。
