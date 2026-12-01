# realsense_d455

RealSense D455 深度相機。資料量大、原廠有 ROS 2 驅動，所以用驅動的 node，不做 ros2_control plugin。這個 package 只放設定（`config/`）；驅動是 Intel 的 `realsense2_camera`，每台相機開一個。

## 驅動

Jazzy 有 apt 套件：`ros-jazzy-realsense2-camera` 4.59.1（含 librealsense 2.59.1）和 `ros-jazzy-image-transport-plugins`（壓縮影像，例如給 Foxglove）。`package.xml` 列了它們，給 rosdep。這一層很大（含 OpenCV），做 image 時放在複製程式之前，才會留在快取裡。

librealsense 用 libusb 直接開相機。container 是 privileged、掛著 `/dev` 的話，主機不需要裝任何東西（也不用 udev 規則）。

驅動的行為：

- topic 在 node 的名稱底下：`<相機>/color/image_raw`、`<相機>/depth/image_rect_raw`（`sensor_msgs/Image`），各自的 `camera_info`，還有壓縮的 `.../compressed`（JPEG / PNG）、`.../compressedDepth`。
- frame：`<相機>_link`，驅動再從它發布光學座標（`<相機>_color_optical_frame`、`<相機>_depth_optical_frame` 等）。`<相機>_link` 的位置由 URDF 給。
- 相機不見再回來（拔插、控制器重置）時，驅動自己會重新連線（`reconnect_timeout` 6 s）。
- 相機在驅動啟動時沒回應的話（「Error starting device: set_xu(...) Connection timed out」），驅動不會結束，只是一直不發布：要看著 `color/camera_info`，啟動後一段時間沒有就重開驅動。
- librealsense 自己會讓一台相機只給一個程式開，所以不用另外上鎖。用 `realsense-viewer` 或 `rs-*` 工具前，先停掉驅動。
- 傳給別台電腦看時用 `.../color/image_raw/compressed`：原始影像太大，走 Wi-Fi 會塞住。只看頻率的話訂 `camera_info`，不要訂影像本身（每秒幾十 MB，會吃 CPU）。

## 接線

- 一定要是 USB 3（5000M 以上）。接頭沒插到底，或線只有 USB 2，相機會用 480M 連上：只能用低解析度，而且 librealsense 常常找不到它、sysfs 也讀不到它的序號。
- 兩台以上時，各接電腦的一個 USB 3 孔，不經過 hub；接在同一個控制器上的話，不要同時啟動（實測兩台同時啟動卡住過 ASMedia 控制器，錯開 5 s 就沒事）。`lsusb -t` 看 bus，`readlink -f /sys/bus/usb/devices/usb<N>` 看是哪個控制器。
- **ASMedia ASM2142/ASM3142 USB 控制器不穩**：兩台的驅動同時重新啟動、或一台的串流停掉再開，控制器就可能卡住：先是相機的控制指令逾時（-110），或控制器自己的指令出錯（`xhci_hcd ...: WARN Set TR Deq Ptr cmd failed`），接著相機從 USB 掉了、再也辨識不到（`device descriptor read -110`、`unable to enumerate`），拔插、重開驅動都救不回來，要重置控制器。卡住後插在它上面的其他裝置也認不到。PCIe 省電（ASPM L1.1、L1.2）讓它更容易卡，見實測。能接別的控制器就不要接它。
- **PCIe 省電**：開始用相機前執行 `python3 udev/asmedia.py power`（這個資料夾的上兩層）：ASMedia 控制器的 L1.1、L1.2 還開著就關掉，到下次開機為止（要 sudo；已經關了就不出聲）。
- **控制器卡住時**（系統紀錄有 `-110`、`unable to enumerate`，ASMedia 孔上的裝置連不上），手動重置所有 ASMedia 控制器，不用重開機：`python3 udev/asmedia.py reset`。它先列出上面接了哪些裝置，確認後才重置（要 sudo）。上面的裝置會斷線幾秒再回來，相機的驅動會自己重新連線。`asmedia.py` 不帶參數是 TUI：每秒更新每個 ASMedia 控制器的省電、上面接了什麼、系統紀錄裡它最近一次重置後的錯誤（有錯誤就提醒可能卡住了），`p` 關省電、`r` 重置（會問）；`asmedia.py status` 印一次。

## 認相機

每台相機有兩個序號，不一樣：

- `serial_no`：相機的序號（相機底下的標籤、`rs-enumerate-devices`），驅動用它開相機。
- USB 的序號（`asic_serial`，`/sys/bus/usb/devices/*/serial`）：不開相機就能看它有沒有插、是不是 USB 3（`speed`）。

所以哪台是哪台要兩個都記。

## 設定

`config/d455.yaml`（每台共用；`camera_name`、`serial_no` 由啟動驅動的人給）：

| 參數 | 值 | 說明 |
|---|---|---|
| `depth_module.depth_profile` | 848,480,30 | D455 深度最準的解析度；規格書 0.4–6 m（約 0.5 m 以內量不到） |
| `rgb_camera.color_profile` | 848,480,30 | 跟深度同大小 |
| `enable_infra1`、`enable_infra2` | false | 紅外線影像不用 |
| `enable_gyro`、`enable_accel` | false | 相機的 IMU 不用 |
| `pointcloud.enable` | false | 用深度影像；點雲要 CPU，用到再開 |
| `align_depth.enable` | false | 深度不對齊到彩色 |
| `publish_tf` | true | `<相機>_link` 到光學座標（只發一次，static） |
| `wait_for_device_timeout` | -1 | 一直等相機插上 |

## 實測

兩台，都接 USB 3（5000M），韌體 5.16.0.1，AMD Ryzen 主機：

- 兩台都照序號找到自己的相機，depth 和 color 都是 848×480、30 Hz（20 秒 571 張，間隔 26–34 ms）。剛啟動的幾秒，彩色在自動曝光調整時會短暫低於 30 Hz。每台相機的驅動約 9% CPU。
- 停掉驅動後 `rs-enumerate-devices` 看得到兩台；再啟動恢復 30 Hz。
- 接在 USB 2（480M）時：librealsense 找不到那台，sysfs 也讀不到它的序號。
- 控制器重置後兩台重新出現，兩個驅動自己找到相機、恢復 30 Hz。
- 兩台接在同一個 ASMedia 控制器上：停掉、啟動一次只做一台時都正常；兩台同時停掉再同時啟動時，控制器卡住。兩台同時啟動時也卡住過一次，之後錯開 5 s 啟動，第一次（剛重置完控制器）兩台都到 30 Hz，系統紀錄沒有 USB 錯誤。
- 2026-11-30，ASMedia 的省電（`/sys/bus/pci/devices/<控制器>/link/l1_1_aspm`、`l1_2_aspm`，預設 1）：一台相機接 ASMedia、控制器剛重置，驅動啟動時正常 30 Hz；再反覆停掉、啟動驅動：
  - 省電開著：第 1 次就失敗（`Set TR Deq Ptr cmd failed`、`Failed to set UVC probe control: -110`，相機從 USB 掉了，再也辨識不到）。
  - 關掉 L1.1、L1.2（`echo 0 | sudo tee .../l1_2_aspm .../l1_1_aspm`，重開機後恢復）：前 9 次都成功（啟動後 1.1–2.9 s 出第一張影像，28–32 Hz），第 10 次失敗（`UVC_GET_DEF`、`set_xu ... timed out`）；再重開驅動，系統也重設了相機，但接著又逾時，控制器卡住。
  - 所以省電是主要的觸發原因，但關掉後晶片本身還是不穩。L1 本身沒有單獨的開關（要 `setpci` 或開機參數 `pcie_aspm=off`），還沒試；也還沒找韌體更新。
- 接在 ASMedia 上的相機在驅動啟動時不回應控制指令（系統紀錄「uvcvideo ...: Failed to query (SET_CUR) UVC control 1 on unit 3: -110」）：驅動 16 s 後放棄啟動（「Error starting device」）但沒有結束，一直沒有影像。相機沒有從 USB 斷開。

## 校正

出廠時已經校正好（鏡頭焦距和畸變、深度和彩色之間的位置，存在相機裡，驅動讀來用）。深度準不準可以用 Intel 的 on-chip 校正檢查「健康值」：小於 0.25 不用動，大於 0.25 建議重新校正。相機要對著有紋理的平面，0.5–2 m，深度有效點太少時檢查會失敗（「Not enough depth pixels」）。

- 檢查方式：先停掉那台的驅動，用 librealsense 跑 `run_on_chip_calibration`（深度 256×144、90 fps），先備份相機的校正表、檢查完放回去，不呼叫 `write_calibration`。注意：只跑 Intel 的 `rs-on-chip-calib` 範例的話，它不印健康值，而且跑完後相機會先用新的校正（沒存，斷電後才恢復）。
- 整體距離偏移（例如實際 1.00 m 量成 1.02 m）才需要 tare 校正，要對著已知距離的平牆。
- 看設定、校正（on-chip calibration、tare）也可以用 Intel 的 `realsense-viewer`（要能開視窗）。
