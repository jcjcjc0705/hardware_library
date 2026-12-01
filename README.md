# hardware_library

硬體資料夾的母版。每個資料夾是一個獨立的 ROS 2 package，機器人 repo 複製需要的資料夾到 `robot_image/hardware/` 使用。架構與規則見 [ros2_control_image](https://github.com/jcjcjc0705/ros2_control_image)。

```
hardware_library/
├── boards/dm_usb2can/           達妙 USB2CAN（hw_transport::CanBus）
├── motors/damiao_hardware/      達妙 DM 關節馬達，MIT 模式
├── motors/oid_wheel_hardware/   OIDelec OID-MINI-CAN 輪轂馬達驅動器，速度模式
├── motors/wheeltec_gripper_hardware/  WHEELTEC MS42DC 夾爪，CAN 位置控制
├── sim/isaac_sim_hardware/      Isaac Sim 後端（hardware:=isaac），透過 Isaac 的 ROS 2 graph；
│                                給有等指令節點的場景用的馬達模型節點和 IMU
└── examples/dm_oid_bench/       測試台：兩顆 DM-J10010-2EC + 一個 OID 輪子，同一個 USB2CAN
```

各資料夾的參數、interface 與注意事項見其 README。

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

## 個別除錯

每個硬體資料夾的 `tools/` 會安裝進 image，以 `ros2 run` 執行：

| 資料夾 | 終端介面 | 其他 |
|---|---|---|
| `damiao_hardware` | `dm_tui.py` | `dm_motor.py`（函式庫；直接執行為唯讀掃描）、`dm_motor_ui.py`（PyQt6 介面）、`dm_bench.py`（直接接轉接器的 1 kHz 量測） |
| `oid_wheel_hardware` | `oid_tui.py` | `oid_wheel.py`（函式庫；直接執行為唯讀掃描）、`oid_wheel_ui.py`（PyQt6 介面） |
| `wheeltec_gripper_hardware` | `gripper_tui.py` | `gripper.py`（函式庫：夾爪的 USB、CH340 USB 轉 CAN、達妙 USB2CAN） |

終端介面可透過 ssh 或 `docker exec -it` 使用，不需要顯示器。各介面的按鍵見各資料夾的 README。

開發板的 port 由 ros2_control 獨佔開啟。在執行中的機器人 container 裡，除錯某一個 port 上的硬體：

```bash
# 1. 讓 ros2_control 釋放 port：同一個 port 上的每個 component 都要；其他 port 上的硬體照常運作
ros2 control set_hardware_component_state dm_motors unconfigured
ros2 control set_hardware_component_state wheel unconfigured

# 2. 除錯（q 離開時會失能馬達、停止輪子）
ros2 run damiao_hardware dm_tui.py --port /dev/can_lf --ids 2,3
ros2 run oid_wheel_hardware oid_tui.py --port /dev/can_lf --ids 5

# 3. 恢復：重新執行 configure 的檢查與使能
ros2 control set_hardware_component_state dm_motors active
ros2 control set_hardware_component_state wheel active
ros2 control list_controllers      # 若 controller 未啟動：ros2 control switch_controllers --activate <名稱>
```

port 仍被佔用時，工具會回報無法獨佔開啟，可用 `fuser -v <port>` 查看佔用者。

PyQt6 介面不隨 image 安裝（約增加 450 MB）。需要時在 container 中 `apt-get update && apt-get install -y python3-pyqt6`，並以 `-e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix` 啟動 container（host 上先執行 `xhost +local:`）。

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
