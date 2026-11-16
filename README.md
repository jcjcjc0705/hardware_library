# hardware_library

硬體資料夾的母版。每個資料夾是一個獨立的 ROS 2 package，機器人 repo 複製需要的資料夾到 `robot_image/hardware/` 使用。架構與規則見 [ros2_control_image](https://github.com/jcjcjc0705/ros2_control_image)。

```
hardware_library/
├── boards/dm_usb2can/           達妙 USB2CAN（hw_transport::CanBus）
├── motors/damiao_hardware/      達妙 DM 關節馬達，MIT 模式
├── motors/oid_wheel_hardware/   OIDelec OID-MINI-CAN 輪轂馬達驅動器，速度模式
└── examples/dm_oid_bench/       測試台：兩顆 DM-J10010-2EC + 一個 OID 輪子，同一個 USB2CAN
```

各資料夾的參數、interface 與注意事項見其 README。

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
| `damiao_hardware` | `dm_tui.py` | `dm_motor.py`（函式庫；直接執行為唯讀掃描）、`dm_motor_ui.py`（PyQt6 介面） |
| `oid_wheel_hardware` | `oid_tui.py` | `oid_wheel.py`（函式庫；直接執行為唯讀掃描）、`oid_wheel_ui.py`（PyQt6 介面） |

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

## 測試台實測（2 × DM-J10010-2EC + OID 輪子，同一個 USB2CAN，24 V）

| 控制頻率 | `/joint_states` | 匯流排 送 / 收（幀/秒） | overrun |
|---|---|---|---|
| 100 Hz | 100 Hz | 300 / 283 | 0 |
| 200 Hz | 200 Hz | 500 / 484 | 0 |
| 500 Hz | 500 Hz | 1100 / 1084 | 0 |
| 1000 Hz | 1000 Hz | 2105 / 2088 | 0 |

1000 Hz 時匯流排負載約 55%。DM 以 kp 20、kd 1 從靜止位置緩慢移動 0.3 rad，穩態誤差 0.03–0.07 rad（減速箱靜摩擦約 1.8 N·m）；輪子指令 3 rad/s，量測平均 3.04 rad/s。
