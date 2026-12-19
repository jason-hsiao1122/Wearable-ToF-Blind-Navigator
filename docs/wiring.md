# ESP32 接線與供電

接線表對應 **ESP32-WROOM-32E 開發板**上的 GPIO 編號，請依開發板絲印和板圖確認。Arduino IDE 選 `ESP32 Dev Module`。ESP32-S3／C3 等其他系列不適用於本儲存庫預設的 Classic Bluetooth 整合韌體。 [ESP32-WROOM-32E 原廠資料表](https://documentation.espressif.com/esp32-wroom-32e_esp32-wroom-32ue_datasheet_en.pdf)

## 訊號接線

| 元件端 | ESP32 或接法 |
| --- | --- |
| TF-Luna 3 腳 TXD | **GPIO16**（UART2 RX） |
| TF-Luna 2 腳 RXD | 留空。ESP32 的 GPIO17 也留空 |
| TF-Luna 5 腳模式選擇、6 腳多功能輸出 | 均留空。5 腳留空選 UART |
| ULN2003 IN1／IN2／IN3／IN4 | 依序接 **GPIO18／19／21／22** |
| 28BYJ-48 馬達插頭 | 接 ULN2003 的馬達插座，控制水平軸 φ |
| 俯仰伺服 PWM | **GPIO23**，控制俯仰軸 θ |
| GY-521 SDA／SCL | **GPIO4／5**，依序接 |
| GY-521 AD0 | 共地，I²C 位址 **0x68** |
| ZERO 常開按鈕（選配） | **GPIO27 ↔ GND** |
| SCAN 常開按鈕（選配） | **GPIO32 ↔ GND** |
| 左／右音訊 DAC（選配） | **GPIO26／25**，各接一路音訊調理與 LM386 |

按鈕使用內建上拉。TF-Luna 端請以原廠接頭方向圖確認針位。原廠列出 UART 為 3.3 V LVTTL。韌體接收 **115200 baud、8N1、9 bytes** 資料幀，距離欄位以公分解析。 [TF-Luna 原廠手冊 §5–6](https://en.benewake.com/uploadfiles/2025/04/20250430174515390.pdf) · [整合韌體腳位](../arduino/tf/esp32_point_cloud.h) · [GY-521 設定](../arduino/tf/gy521.h)

## 供電與共地

| 元件端 | 正電源 | 地線 |
| --- | --- | --- |
| ESP32 開發板 | 桌上先用 USB | 板上 GND 接共地 |
| TF-Luna | **1 腳 → 外部穩壓 5 V**，原廠範圍 3.7–5.2 V | **4 腳 → 共地** |
| ULN2003／28BYJ-48 | 依步進馬達與板標示。專題使用 5 V 版，核對後接外部穩壓 5 V | 驅動板電源負端接共地 |
| SG90／校正用 MG90S | 符合實物規格的外部穩壓支路 | 伺服電源負端接共地 |
| GY-521 | **VCC → ESP32 3V3** | **GND → 共地** |
| LM386（選配） | 依晶片型號或模組額定值供電 | 放大器 GND 接共地 |

斷電後再接線。先量外部支路電壓和極性，再接負載。USB 供電的 ESP32 只與外部支路共地及連訊號，外部正電源獨立送到負載。馬達與放大器回流各自回到電源地。GPIO23 只送 PWM，伺服由外部電源供電。實際電源容量須在雙馬達與音訊同時工作時量測壓降及重啟情況。通電讓馬達動作前拔掉兩支機構定位銷。 [TF-Luna 原廠規格](https://en.benewake.com/uploadfiles/2025/04/20250430174515390.pdf) · [TowerPro SG90 Digital 原廠規格](https://towerpro.com.tw/product/sg90-7/)

## 本地雙聲道

| 聲道 | 路徑 |
| --- | --- |
| 左 | GPIO26 → 隔直、衰減 → 左 LM386 → 輸出耦合 → 左 8 Ω 喇叭 |
| 右 | GPIO25 → 隔直、衰減 → 右 LM386 → 輸出耦合 → 右 8 Ω 喇叭 |

- 若用現成模組，先核對輸入、VCC、GND 和喇叭端子，確認隔直、音量衰減和輸出耦合已在模組上或另行加入。
- 若用裸晶片，依 TI 資料表圖 9-1 接出單路 20 倍增益測試電路並配置去耦與輸出穩定網路。DAC 經隔直及衰減送入 3 腳，2、4 腳接地，6 腳接符合料號規格的電源，1、8 腳留空。5 腳經輸出耦合電容接喇叭，按原廠電路圖核對電容極性。
- 兩顆喇叭各用獨立放大通道。手上只有一路 LM386 時，先做單聲道測試。從最低輸入振幅開始，待命時送 `tone` 檢查實際出聲，確認兩軸運動時是否引入雜音。

[TI LM386 資料表（圖 9-1）](https://www.ti.com/lit/ds/symlink/lm386.pdf) · [ESP32 I2S DAC 原廠文件](https://docs.espressif.com/projects/esp-idf/en/v4.4.8/esp32/api-reference/peripherals/i2s.html)

## 通電順序

1. 先以 USB 供電給 ESP32，逐項確認 GY-521、TF-Luna。馬達與放大器先保持斷電，待需要時逐路接上。
2. 馬達接上前拔定位銷，依[燒錄、校正與操作](quickstart.md)先驗證中心與方向，再跑單層掃描。正式 `auto` 的俯仰指令範圍為 **θ 30–150°**，水平為 **φ ±60°**，安裝間隙須逐台檢查。
3. 先完成 USB 序列和掃描驗證，再加入本地音訊或 AirPods。AirPods 使用 Classic A2DP，直接和 ESP32 配對。供電重啟、喇叭雜音與藍牙音訊延遲分開記錄。

舊版 Nano、固定俯仰及獨立校正使用各自設定。 [韌體參考](../arduino/tf/README.md) · [GY-521 獨立校正](../arduino/esp32_gy521_calibration/README.md)
