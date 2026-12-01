# dm_usb2can

達妙 USB2CAN 轉接器的 transport plugin：`dm_usb2can/Usb2Can`（`hw_transport::CanBus`）。轉接器為 USB CDC 序列埠（921600 baud），使用自有的封包格式，只送標準資料幀。

## 參數

於 URDF `<hardware>` 中以 `transport.<名稱>` 傳入，或作為 `can_tool` 的 `key=value`。

| 參數 | 預設值 | 說明 |
|---|---|---|
| `baudrate` | `921600` | 序列埠速率 |
| `write_timeout_ms` | `20` | 寫入逾時。匯流排上沒有裝置回應 ACK 時，轉接器的緩衝會滿而停止接收 |
| `stats_period` | `0` | 每隔幾秒記錄一次流量：每秒送出、收到、被拒絕的幀數，最長的資料空檔，0 表示關閉 |
| `trace_file` | 無 | 將每一幀（送出、收到、轉接器狀態）連同時間寫入檔案，除錯用 |

## 轉接器的特性

- 一次寫入只能包含一幀；多幀合併寫入時全部會被丟棄。本 plugin 每幀各寫一次。
- 停止讀取後才到達的回覆會留在轉接器中，之後的回覆都會延遲數幀。`close()` 會先繼續讀取 100 ms 再關閉。
- 在同一個轉接器上，若連續送出多幀給 OID 輪子驅動器，同時又有其他裝置的流量，轉接器會進入慢速模式：每約 48 ms 才送出一批約 9 幀的回覆，吞吐量降至約 150 幀/秒，直到轉接器斷電（拔插 USB）才恢復；USB reset 無效。`oid_wheel_hardware` 因此每個週期最多送一幀給每個輪子。
  - 發生時的徵兆：`stats_period` 顯示收到的幀數遠少於送出的幀數，且最長資料空檔約 47 ms。

## 除錯

```bash
ros2 run hw_transport can_tool send dm_usb2can/Usb2Can /dev/ttyACM0 7FF#0200330700000000 -w 300   # 讀 DM CAN ID 2 的 Master ID
ros2 run hw_transport can_tool send dm_usb2can/Usb2Can /dev/ttyACM0 005#0F00 -w 300               # 查詢 OID 輪子 5 的故障碼
```

序列埠以獨佔方式開啟，同時間只能有一個程式使用（包括 `dm_motor.py` 等 Python 工具）。
