# VisionEcho｜穿戴式 ToF 掃描與聲音提示

VisionEcho 是光子學實驗專題。TF-Luna 單點測距模組裝在雙軸雲台上，由 28BYJ-48 控制水平角、SG90 控制俯仰。ESP32 結合固定底座上的 GY-521 姿態資料估計地面與障礙，產生方向性聲音提示，並可把掃描資料送到電腦查看。

本指南以 **ESP32-WROOM-32E、v2 感測器載台、Arduino ESP32 核心 2.0.16** 為重現基準。這是實驗室原型，測試時請保留手杖等既有輔具並由明眼者陪同。安靜或沒有回波時，前方仍可能有未掃到的障礙。

| 正式程式 | 操作用途 |
| --- | --- |
| [`arduino/tf/tf.ino`](arduino/tf/tf.ino) | 燒錄到 ESP32，控制掃描、測距、姿態估計與聲音提示 |
| [`scripts/demo_map_server.py`](scripts/demo_map_server.py) | 在電腦端開啟瀏覽器 3D 地圖，接收即時串流、錄製或重播 |

## 從零組裝

從 GitHub 下載整個儲存庫並解壓，可使用 **Code → Download ZIP** 或以下指令。後續命令在包含 `arduino/` 和 `scripts/` 的儲存庫根目錄執行。

```powershell
git clone https://github.com/jason-hsiao1122/Wearable-ToF-Blind-Navigator.git
cd Wearable-ToF-Blind-Navigator
```

| 順序 | 文件 | 完成條件 |
| --- | --- | --- |
| 1 | [備料、列印與組裝](docs/assembly.md) | 備齊五個列印件和電子零件，裝好雲台，兩軸及線束能自由移動 |
| 2 | [ESP32 接線與供電](docs/wiring.md) | 核對 TF-Luna、ULN2003、伺服、GY-521 和共地，依需求接音訊 |
| 3 | [燒錄、校正與操作](docs/quickstart.md) | 用 USB 確認回應、校正底座和兩軸，先完成單層掃描再啟動自動掃描 |
| 4 | [台架驗收與紀錄](docs/test-procedure.md) | 實際核對測距、角度、回零、點雲與聲音，保存量測紀錄 |

正前方為 **θ = 90°、φ = 0°**，向下時 θ 增加，向左時 φ 增加。通電前先拔掉兩支機械定位銷，第一次試動從小角度開始。

## 先看模擬展示

在本儲存庫根目錄執行。安裝 Python 3 與 Node.js 後，瀏覽器 3D 模擬可直接執行。

```powershell
python scripts/demo_map_server.py --sim l_turn,table,head_beam
```

開啟 [localhost:8765](http://localhost:8765)。實機串流、Python 即時深度圖和錄製重播見 [視覺化工具](docs/demo-3d-map.md)。

## 設計與驗證紀錄

| 文件 | 內容 |
| --- | --- |
| [韌體指令與資料格式](arduino/tf/README.md) | ESP32 指令、回報格式、步進排程及舊版 Nano 實驗入口 |
| [走廊掃描架構](docs/corridor-scan-architecture.md) | 地面鎖定、掃描路徑、重訪排程與取捨 |
| [v2 載台設計](cad/gimbal-beam-clearance-redesign-plan.md) | 光束遮擋、機構偏移與 CAD 推估 |
| [開發與走廊測試紀錄](docs/development-log.md) | 舊版實機觀察、修正、重播與模擬結果 |

既有走廊紀錄曾觀察到高度校正和地面分類誤判。後續版本已有編譯與主機測試紀錄，實際裝配公差、回零重複性、漏報率、耳機延遲及藍牙同時連線仍須依每台裝置逐項驗收。

### 軟體檢查

ESP32 編譯需先安裝核心 2.0.16，提示音對照測試需 Node.js 與 `g++`，Python 測試需先安裝 [requirements.txt](requirements.txt)。

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32 arduino/tf
node scripts/check_corridor_update.js
python -B scripts/test_esp32_point_cloud.py
```
