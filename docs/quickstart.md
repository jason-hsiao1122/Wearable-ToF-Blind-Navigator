# 燒錄、校正與操作

本流程從組好的雲台開始。先完成 [機構組裝](assembly.md) 和 [ESP32 接線](wiring.md)，把雲台放在穩固的台架上，保留活動空間與可立即切斷的馬達電源。

## 1. 燒錄 ESP32

1. 安裝 Arduino IDE。在「偏好設定 → 額外的開發板管理員網址」加入下方 Espressif 套件索引。到開發板管理員安裝 **esp32 by Espressif Systems 2.0.16**。 [官方安裝步驟](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html)
2. 從完整下載的儲存庫開啟 [tf.ino](../arduino/tf/tf.ino)，保留同目錄的所有 `.h`。選 **ESP32 Dev Module** 及插拔 USB 資料線時新增的序列埠。ESP32 版使用板套件內建的函式庫。
3. 保持馬達供電關閉，上傳程式。開啟序列監控視窗，設 **115200 baud、Newline（換行 LF）**。送 `ping`，應收到 `PONG,1`。若要重看開機訊息，保持馬達供電關閉，再按開發板的 EN／RESET。
4. 確認開機收到 `IMU,gy521_ready`。收到 `IMU,gy521_missing` 時，先查 3.3 V、共地、SDA／SCL 及 AD0。未使用耳機時可在這次開機送 `airpods off`，停止對預設耳機的重試。

Espressif 套件索引

```text
https://espressif.github.io/arduino-esp32/package_esp32_index.json
```

也可在儲存庫根目錄使用 Arduino CLI。先在 CLI 設定上方的套件索引並安裝 `esp32:esp32@2.0.16`，將 `COM14` 換成 USB 埠。

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32 arduino/tf
arduino-cli compile --upload --port COM14 --fqbn esp32:esp32:esp32 arduino/tf
```

## 2. 調平與建立兩軸基準

1. 在未掃描時，把**固定底座**平放在水平桌面並保持靜止，送 `level`。用 `settings` 確認 IMU 與校正值。重裝或重新定向 GY-521 後重做。送 `pose`，對照向左轉時 yaw 增加、低頭時 pitch 變負。方向不符時核對 [gy521.h 的軸向設定](../arduino/tf/gy521.h)，重燒後重新調平。
2. 新裝伺服先取下舵盤，按[機構說明的置中流程](assembly.md#伺服置中)定位花鍵。韌體內的脈寬換算取自 MG90S 紀錄。使用 SG90 或替換伺服時，依實物核對水平、中間點和可用行程。
3. 確認兩支定位銷已拔出。將水平指針對準底座 0° 刻線，打開馬達供電，避開轉動範圍後送 `zero`。收到 `ZERO,0` 即建立人工水平參考，送出時線圈會上電。
4. 先送 `home`，收到 `HOME,done` 時看實際俯仰指針是否對準 90°。有異音、卡住或角度明顯不符時停機並斷馬達電源，修正舵盤索引或[伺服換算參數](../arduino/tf/esp32_point_cloud.h)後再試。
5. 先用 `scan 90` 做水平單層試掃（指令範圍為 φ ±20°）。用已知距離的霧面目標確認有有效回波。接著在待命時分次試 `scan 85`、`scan 95`，核對俯仰方向。每次等 `END,...` 後可送 `home` 確認回零，再做下一項。機械間隙、線束鬆弛和回零檢查見 [台架驗收](test-procedure.md)。

## 3. 啟動與停止掃描

1. 先確認機構能涵蓋自動掃描的指令包絡 **θ 30–150°、φ ±60°**，再把底座固定在看得到前方平地的位置。初次整合先在台架完成。
2. 如果裝置的配戴位置或高度改過，從底座調平的狀態量測兩轉軸交點離地高度，再在待命時送 `height 1.55`（依實測值替換，單位 m），或送 `height auto` 由地面回波估計。送 `settings` 檢查。更換高度無須重做 `level`，除非 GY-521 與底座的相對安裝改變。
3. 對準正前方後送 `zero`、`auto`。若剛以 `home` 回到已設零點，可直接送 `auto`。保持底座靜止，等 `FLOOR,locked` 或 `FLOOR,relocked`、地面高度有效且起步提示結束，再開始展示。
4. `home` 停止掃描、回既有零點並保持，`HOME,done` 後仍可再啟動。`stop` 停止並釋放馬達，重新掃描前須人工對準再送 `zero`。軟體回零以指令與累計步數為基礎，請看實體刻度確認。若已接按鈕，ZERO 對應 `zero`；SCAN 在待命時開始，運轉中停止。

## 4. 聲音和畫面

- **本地喇叭**依 [LM386 接線](wiring.md#本地雙聲道) 安裝。音量先調低，待命時送 `tone`，確認兩路都能播放。`AUDIO,test_tone_done` 是韌體回報，請另外確認實際出聲。
- **AirPods（選配）**先讓耳機進入配對模式，送 `airpods AA:BB:CC:DD:EE:FF`（換成耳機 Bluetooth Classic 位址）。看到 `AUDIO,airpods_streaming` 後以 `tone` 試音。`bt` 顯示 SPP／A2DP 狀態，`airpods off` 停止耳機連線與重試。取得位址與排查方式見[韌體指令](../arduino/tf/README.md#airpods)。耳機與電腦藍牙串流並用時須另測穩定性。
- **提示音**反映目前的判別結果。用固定目標分別確認左、正前、右三個方向，並在沒有提示時查看有效回波和覆蓋區域。障礙一般警示、緊急警示、疑似落差及起步故障可從 `CUE` 行辨認。安靜時仍可能有遮擋、弱回波或未掃區域。

## 5. 開啟正式的瀏覽器 3D 地圖

先關閉佔用同一個埠的序列監控。第一次先用 USB，若要改走藍牙資料傳輸，在 Windows 配對 ESP32 的 `TF-Luna-3D`，選它的**傳出** COM 埠。

在儲存庫根目錄執行下列指令，把 `COM14` 換成實際埠號。

```powershell
python -m pip install pyserial
python scripts/demo_map_server.py --port COM14
```

打開 [localhost:8765](http://localhost:8765)。右上角指令框可先送 `ping` 確認收到 `PONG,1`，再操作已校正的雲台。伺服器連線後會送 `map on`。錄製、重播與畫面說明見[瀏覽器 3D 地圖](demo-3d-map.md)。

## 常見狀況

| 狀況 | 檢查 |
| --- | --- |
| 沒有 `PONG,1` | 核對 USB 資料線、埠號、115200 和換行設定，關閉其他佔用同一埠的程式 |
| 無有效距離 | 查 TF-Luna 1／4 腳供電、3 腳接 GPIO16、5 腳懸空及接頭方向；用 `map detail` 看 `R` 行的失效原因 |
| 一直收到 `startup_stand_still` | 查 IMU、靜止時的 `pose`、前方地面回波與高度設定 |
| 平地反覆報下降 | 對照轉軸離地實測值和 `settings`；確認安裝方向及 `level` 校正，再以 `height auto` 或實測高度重新啟動 |
| `HOME,done` 但刻度偏移 | 量偏差，查聯軸器、相序、步數換算或失步；停機後重新人工對準 |
| 有提示事件卻聽不到 | 先用 `tone` 查聲音路徑；耳機再查 `bt`，喇叭查 DAC 左右腳位及放大器供電 |
