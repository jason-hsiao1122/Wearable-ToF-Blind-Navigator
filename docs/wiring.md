# TF-Luna 掃描雲台接線說明

2026-11-30（Asia/Taipei）

整合版使用 **ESP32-WROOM-32E 開發板**，韌體已實作 TF-Luna UART 測距、水平步進與俯仰伺服控制、ZERO／SCAN 按鈕、USB／藍牙點雲輸出，以及本地雙聲道／AirPods 提示音。ATmega328P Nano 也有獨立的雙軸掃描版本。開啟同一個 `tf.ino` 時，Arduino IDE 的板型選擇決定編譯哪個版本。下表對應目前原始碼。 [主程式](../arduino/tf/tf.ino) · [ESP32 腳位與掃描設定](../arduino/tf/esp32_point_cloud.h) · [Nano 腳位與掃描設定](../arduino/tf/scan_config.h)

## 訊號接線

依實際使用的控制板選一欄。ESP32 欄用 **GPIO 編號**，請對照開發板絲印。常開按鈕各用兩個端子，一端接表列腳位，另一端接同一塊控制板的 GND。韌體已啟用內建上拉。 [ESP32-WROOM-32E 原廠規格](https://documentation.espressif.com/esp32-wroom-32e_esp32-wroom-32ue_datasheet_en.pdf)

| 元件端 | ESP32 整合版 | ATmega328P Nano 版 |
|---|---|---|
| TF-Luna **3 腳 TXD** | **GPIO16**（UART2 RX） | **D0／RX** |
| TF-Luna **2 腳 RXD** | 懸空，GPIO17 留空 | 懸空。若用 Nano 設定程式送命令，D1／TX 須經 5 V → 3.3 V 電平轉換後才接 RXD |
| TF-Luna **5 腳模式選擇、6 腳多功能輸出** | 兩腳均留空，選用 UART | 同左 |
| ULN2003 **IN1、IN2、IN3、IN4** | **GPIO18、GPIO19、GPIO21、GPIO22**，依序接 | **D2、D3、D4、D5**，依序接 |
| 28BYJ-48 馬達插頭 | 插入相容 ULN2003 驅動板的馬達插座，控制水平角 φ | 同左 |
| 俯仰伺服 **PWM 訊號線** | **GPIO23**，控制極角 θ | **D9**，控制極角 θ |
| ZERO 按鈕 | **GPIO27 ↔ GND** | 開機前人工對準，使用軟體起始參考 |
| SCAN 按鈕／暫停按鈕 | **GPIO32 ↔ GND**，開始或停止 | **D6 ↔ GND**，減速回參考位置並暫停。回到暫停狀態後再按一次恢復 |
| 本地喇叭音訊 | **GPIO26 左、GPIO25 右**，接各自的 LM386 輸入電路 | Nano 掃描版未實作音訊 |

TF-Luna 依原廠接頭方向圖辨認腳位。**1 腳是電源正端，4 腳是 GND**。原廠列出供電範圍 3.7–5.2 V，UART 訊號為 3.3 V LVTTL。5 腳留空時使用 UART，接地會切換為 I²C。程式預期 **115200 baud、8N1、9 位元組資料幀**，距離以公分表示。 [Benewake 原廠手冊 §5–6 與接頭方向圖](https://en.benewake.com/uploadfiles/2025/04/20250430174515390.pdf#page=12)

Nano 的 D0 與板上 USB 串口共用。**上傳前先關馬達電源並拔下 TF-Luna TXD → D0**，上傳完成後斷電接回。使用 Nano 主掃描時，USB 終端只接收記錄。若 D0 共線造成持續收包或校驗異常，需要依實際 Nano 板圖確認 USB 橋接器與 D0 的連接。 [Nano UART 接線與一次性設定](../arduino/tf/README.md#一次性更改感測器頻率)

## 供電與共地

| 元件 | 電源正端 | 電源負端 |
|---|---|---|
| ESP32 或 Nano 開發板 | 桌上測試可用 USB 供電 | 板上 GND 接共地 |
| TF-Luna | **1 腳 → 外部 5 V 穩壓支路**，接線前量測電壓及極性 | **4 腳 → 共地** |
| ULN2003 與 28BYJ-48 | 已有 **5 V 版**馬達紀錄。核對手上馬達銘牌及驅動板標示後，將驅動板馬達電源正端接外部 5 V 穩壓支路 | 驅動板電源負端接共地 |
| SG90／校正時使用的 MG90 | 供電線接符合實物規格的外部穩壓電源。以 TowerPro SG90 Digital 為例，原廠標示 4.8 V | 地線接共地 |
| 左、右 LM386 | 各路 VCC 接符合晶片料號及電路額定的穩壓支路 | 各路 GND 接共地 |

先斷電接線。控制板、感測器、驅動板、伺服與放大器的地線接到共同參考地，馬達與放大器的電源回流各自接回電源地。外部電源正端分別接所需負載，USB 供電的開發板只接共地與訊號。伺服線序以實物或規格確認，GPIO23／D9 只提供 PWM。讓 TF-Luna 與伺服線束在兩軸活動時保有餘量，再固定在底座。 [SG90 Digital 原廠規格](https://towerpro.com.tw/product/sg90-7/) · [雲台裝配與走線](assembly.md) · [5 V 步進馬達紀錄](../outputs/tf-rosette-nano/validation.md)

## 左右喇叭與 LM386

ESP32 整合版用內建 DAC 輸出類比訊號。左、右各需要一個 LM386 放大通道及一顆 **8 Ω** 喇叭。若手上只有一路 LM386，可先接一顆喇叭量測。 [ESP32 I2S DAC 聲道對應](https://docs.espressif.com/projects/esp-idf/en/v4.4.8/esp32/api-reference/peripherals/i2s.html) · [音訊程式](../arduino/tf/esp32_scan_audio.h)

| 聲道 | 整合版 DAC | 訊號路徑 |
|---|---|---|
| 左 | **GPIO26** | 隔直與衰減 → 左 LM386 → 輸出耦合 → 左 8 Ω 喇叭 |
| 右 | **GPIO25** | 隔直與衰減 → 右 LM386 → 輸出耦合 → 右 8 Ω 喇叭 |

- **已有放大模組**時，依實際板圖辨認音訊輸入、電源與喇叭端子。確認模組是否已具備輸入隔直、音量衰減及輸出耦合，再補缺少的部分。喇叭接放大器的喇叭端，兩路放大輸出各自獨立。
- **使用裸 LM386 晶片**時，可採 TI 圖 9-1 作為單路設計起點。DAC 經隔直及衰減後送到 **3 腳**，**2、4 腳**接地，**6 腳**接電源且就近去耦。**5 腳**經輸出耦合電容接喇叭正端，喇叭另一端接地。若用有極性電容，正端朝 **5 腳**。**1、8 腳**留空為 20 倍電壓增益。輸出端的穩定網路依原廠電路圖接法。先從最低輸入振幅試起。 [TI LM386 圖 9-1 與 §10 供電](https://www.ti.com/lit/ds/symlink/lm386.pdf#page=10)

## 首次通電確認

1. 先只接 TF-Luna 與控制板。ESP32 可上傳測距檢查程式，以 USB 序列監控確認有有效距離資料。ESP32 整合版使用 Arduino IDE 的 **ESP32 Dev Module** 與 Espressif Arduino 核心 **2.0.16**。 [TF-Luna 檢查程式](../arduino/esp32_tf_luna_check/esp32_tf_luna_check.ino) · [整合版操作](../arduino/tf/README.md)
2. 核對兩軸的方向、中心及線束餘量。要上電驅動馬達，先拔除機構的對準銷。正前方是 `θ = 90°、φ = 0°`，朝左為正 φ，向下時 θ 增加。ESP32 現行預設 **啟用俯仰**，`auto` 的指令包絡為 **θ 30–170°、φ ±60°**。先分軸小幅試動，確認機構、線束與光窗間隙，再啟動全範圍掃描。若只要固定俯仰掃描，須在 ESP32 設定 `ENABLE_TILT_SERVO = false` 並重傳，再手動固定感測器於設定角度（預設下俯 15°）。Nano 版的指令包絡為 **θ 30–150°、φ ±60°**，上電或重置前須人工對準，因為韌體預設會自動掃描。
3. ESP32 待命時先對準水平正前方，按 **ZERO** 再按 **SCAN**，也可用 USB 終端（115200 baud、Newline）依序送 `zero`、`auto`。再按 **SCAN** 或送 `stop` 會停止掃描及關閉馬達輸出。水平零點使用人工對準，現行原始碼無霍爾歸零輸入。
4. 確認本地音訊時，先以低音量分別試左聲道、右聲道與雙聲道。接回整合版後，用 0.20–3.00 m 內的有效回波確認提示音與左右方向，並觀察雙馬達同動時的供電壓降、雜音與重啟。ESP32 可用 USB 或藍牙 `TF-Luna-3D` 傳點雲。AirPods 由 ESP32 透過 Bluetooth Classic A2DP 播放，無額外接線。 [點雲與 AirPods 操作](../arduino/tf/README.md)

## 獨立測試程式的接線差異

| 程式 | 接線差異 |
|---|---|
| ESP32 馬達檢查 | 沿用 GPIO23 與 GPIO18／19／21／22。執行 `probe` 時，把 GPIO23 的伺服訊號分接到 GPIO27。**先移除 GPIO27 的 ZERO 按鈕接線**。 [馬達檢查程式](../arduino/esp32_motor_check/esp32_motor_check.ino) |
| ESP32 MG90 校正 | 單接 GPIO23、伺服外部電源及共地。校正值要填入整合版脈寬換算並重新上傳，才會用於掃描。 [MG90 校正操作](../arduino/esp32_mg90_calibration/README.md) |
| ESP32 GY-521 雙馬達校正 | GY-521 的 **SDA → GPIO4、SCL → GPIO5、VCC → 3V3、GND 與 AD0 → 共地**。伺服 PWM 和 ULN2003 沿用上表。 [GY-521 接線與校正操作](../arduino/esp32_gy521_calibration/README.md#gy-521-接線) |
| ESP32 舊版 PWM 音訊測試 | **GPIO25 左、GPIO26 右**。測試較早的 PWM 程式時按此接線，換回整合版 DAC 時依上表調回左右。PWM 測試也須經訊號調理與放大後再驅動喇叭。 [PWM 音訊測試程式](../arduino/audio/audio.ino) |
| ESP32 舊版獨立點雲／AirPods 測試 | 獨立點雲沿用 TF-Luna 單向 UART 和 ULN2003 接線。獨立 AirPods 測試只需要 USB 供電的 ESP32 和可配對耳機。 [獨立點雲程式](../arduino/esp32_point_cloud/esp32_point_cloud.ino) · [獨立 AirPods 測試](../arduino/esp32_airpods_check/esp32_airpods_check.ino) |
| Nano 馬達校正 | 沿用 D9 與 D2–D5。因為會從 USB 傳送互動指令，應拔除 TF-Luna TXD → D0，RXD 維持懸空。 [Nano 校正操作](../arduino/motor_calibration/README.md#接線與上傳) |

目前可核對的是原始碼腳位、操作流程與原廠規格。實機的伺服型號與安全行程、ULN2003 驅動板型號、LM386 完整料號與通道數、放大器供電與增益、喇叭額定功率及整機雙軸／音訊同動結果均待核對。
