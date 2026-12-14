# 測試步驟

更新：2026-12-04（Asia/Taipei）。

目前所有數字都是**模擬**或**設計值**，還沒有**實測**。下面的步驟由簡單到困難排列。前兩步不需要戴上裝置，第 5 步才實際走路。

每一步量到的數字都可以填回模擬重跑。測完後，把結果寫進 [`device-usage-rules.md`](device-usage-rules.md) 第 8 節，並標成【實測】。

## 第 0 步：聽測（不需要硬體，約 15 分鐘）

1. **戴上耳機**，用瀏覽器打開 [`scripts/listening_test.html`](../scripts/listening_test.html)。不需要網路。
2. 兩種聲音各做至少 30 題：
   - 「純音」：目前裝置用的提示音；
   - 「雜訊」：寬頻聲。
3. 每題聽完，在半圓上點出你聽到的位置。做完後按下載 CSV。
4. 看 A、B、C 三種方式的 σ：
   - B 比 A 小：新的頭部模型有用。
   - C 明顯比 B 小：才值得把 HRTF 放進 ESP32。
5. 回填模擬：
   - A 的 σ 填入 `scripts/use_scenarios.js` 的 `MODEL.azSigmaOldDeg`；
   - B 的 σ 填入 `MODEL.azSigmaNewDeg`；
   - 然後執行 `node scripts/simulate_cue_side.js 12`。

## 第 1 步：桌上測試（ESP32 接 USB，不戴）

1. 燒錄，`COMx` 換成 ESP32 的 USB 埠：

   ```powershell
   & "C:/Program Files/Arduino CLI/arduino-cli.exe" compile --upload -p COMx --fqbn esp32:esp32:esp32 arduino/tf
   ```

2. 打開序列埠監看（115200）。把底座平放在水平桌面上，靜止時送 `level`。每台裝置只要做一次。
3. 送 `pose`，動手檢查 GY-521 的軸向：
   - 往前傾（低頭）時，pitch 要變負（抬頭為正）。
   - 往左轉時，yaw 要變大（往左為正）。
   - 正負號或軸向不對時，請改 `gy521.h` 的 `AXIS_MAP` / `AXIS_SIGN`，再重測。
4. 讓它掃描 2 分鐘，注意有沒有異音或卡頓。
5. **檢查步進馬達有沒有失步**：
   - 開始前，記下轉台指針在刻度環上的位置。
   - 掃描結束、回到 φ 0° 後，指針應該對回 0°。偏了幾度，就是失步了幾度。
   - 掃描時也看伺服：θ 指針應該在 30–150° 之間，不能撞到限位。

## 第 2 步：3D 畫面檢查（戴上，原地）

詳細說明見 [`demo-3d-map.md`](demo-3d-map.md)。

1. 安裝 pyserial：`pip install pyserial`。
2. 在 Windows 配對藍牙 `TF-Luna-3D`。
3. 執行 `python scripts/demo_map_server.py --port COM14 --log test1.log`，再打開 http://localhost:8765 。
4. 戴上裝置後站著不動，直到「開機請站穩」的提示停止。
5. 檢查以下各項：

| 檢查項目 | 正常 |
|---|---|
| 牆和地板的位置 | 平的，位置正確 |
| 轉頭時的點雲 | **不跟著轉** |
| 送 `settings`，看學到的感測器高度 | 和捲尺量的帽子高度相差 ±3 cm 以內 |
| 畫面上的掃描模式 | 走路時會在 r（玫瑰瓣）、p（地面補掃）、h（頭部補掃）之間切換 |

`--log` 存下的紀錄之後可以用 `--replay` 重播，也可以交給別人分析。

## 第 3 步：步長（走廊）

1. 用捲尺量一段 10 m 的直線走廊。
2. 送 `pose` 記下起點，用平常速度走完 10 m，再送一次 `pose`，比對推算的距離。
3. 來回走 5 趟。如果每趟偏差的比例都差不多，就可以校正步長公式 `strideA` / `strideB`。

## 第 4 步：藍牙延遲

1. 用手機錄影（最好用慢動作），畫面要同時拍到你的手和裝置。
2. 手快速伸進 TF-Luna 前方 0.5 m 處，數從「手進入光束」到「聽到聲音」隔了幾格畫面。
3. AirPods 和有線耳機各量 5 次。
4. 把 AirPods 的實際延遲填入 `arduino/tf/esp32_scan_audio.h` 的 `A2DP_LATENCY_S`。目前的設計值是 0.20 s。

## 第 5 步：實際走測

**一定要拿手杖，並由一位看得見的人陪同。**

1. 依下列順序測試，每種至少 10 趟：
   1. 空走廊
   2. 背包
   3. 垃圾桶
   4. 12 cm 低箱
   5. 頭部高度的橫桿（用泡棉條等軟的東西）
   6. 下樓梯
2. 以 0.6 m/s 慢慢走過去。
3. **樓梯只測下樓，而且陪同的人要站在樓梯旁。**
4. 每趟填一行 [`walk-test-log-template.csv`](walk-test-log-template.csv)：

| 欄位 | 填什麼 |
|---|---|
| `date_time` | 日期時間（Asia/Taipei） |
| `place` | 地點 |
| `obstacle` | clear / backpack / bin / low_box / head_beam / stairs_down |
| `trial` | 第幾趟 |
| `speed` | slow / normal |
| `earphone` | airpods / wired |
| `first_warn_m` | 第一次聽到警告時離障礙的距離（m）；沒有警告就留空 |
| `side_correct` | 第一次選的閃避方向對不對（1 / 0） |
| `side_hint_heard` | 有沒有聽到可通過一側的輕響（1 / 0） |
| `false_alarm` | 空走廊時有沒有誤報（1 / 0） |
| `touched` | 有沒有碰到障礙（1 / 0） |
| `notes` | 備註 |

5. 把結果和模擬表比較，例如下樓梯模擬為 100%、低箱為 50%。哪一項差很多，就表示模擬在那裡的假設不對。

## 先不用測

戶外和玻璃。模擬已經知道這兩種效果差，等室內確認沒問題再測。
