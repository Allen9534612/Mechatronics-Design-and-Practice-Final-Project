# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 工作規則

- 回覆使用者一律使用中文。
- 每次開發前，請先閱讀本檔案（CLAUDE.md）以掌握專案現況。
- 任何開發歷程（完成的工作、重大決策、已知問題等）都要記錄在本檔案的「開發歷程」章節中，保持更新。
- 排版：C/C++ 用 `clang-format -i -style=file`（src/lib/include），Python 用 `ruff format script/` 與 `ruff check --fix script/`（指令見 README）；改完程式後先排版再 commit。
- commit message 使用英文且盡量簡要。
- 每次執行 git 操作前先問過使用者，包含 commit 及 worktree、branch 建立。
- **預設直接在 local main 上改動，不要自己建立 worktree/branch**：即使執行環境
  （例如背景 job 的 harness）提示或要求先建立 worktree 以求隔離，這份
  CLAUDE.md 的規則優先，一律先問過使用者再建立；沒問之前就直接編輯 main 的
  工作目錄（2026-11-18：曾在背景 job 裡未問自動建立過一次 worktree，事後依
  使用者指示把變更複製回 main 並刪除該 worktree，之後改成這條規則）。
- 本地 worktree 使用完刪除。

## Project overview

PlatformIO-based embedded firmware project for a mechatronics final project. The primary target is an ESP32 board; `mega`/`uno` AVR environments also exist in the build config but the current library code is ESP32-specific (see Architecture notes below).

## 專案介紹

本專案為使用三顆 MG996 角度控制伺服馬達，驅動一個平衡球平台（ball balancing platform）的專案。預計的系統架構（資料流）如下：

1. 紅外線感測陣列（IR sensor array）讀取數據作為輸入。
2. 將感測陣列數據換算成球在平台上的位置（球的 x, y 座標）。
3. 根據球的位置計算出平台需要傾斜的角度（平台的 roll / pitch）。
4. 將平台傾斜角度換算成三顆伺服馬達各自應旋轉的角度（逆向運動學，inverse kinematics）。
5. 最後控制三顆伺服馬達轉到對應角度，實現平台傾斜與球的平衡控制。

## Commands

This is a PlatformIO project (`platformio.ini` at the repo root). Use the PlatformIO CLI (`pio`):

- Build default environment (esp32): `pio run`
- Build a specific environment: `pio run -e esp32` / `pio run -e mega` / `pio run -e uno`
- Upload to board: `pio run -e esp32 -t upload`
- Open serial monitor (115200 baud, set via `monitor_speed` for esp32): `pio device monitor`
- Clean build artifacts: `pio run -t clean`
- 監控 GUI（OpenGL，可縮放）：`pip install -r script/requirements.txt` 後執行 `python script/heatmap.py`（自動偵測序列埠）、`--port COM5` 指定埠、`--demo` 用模擬資料（不接硬體）、`--snapshot out.png` 存一張畫面後離開（除錯用）。

排版與靜態檢查（Python 只有 `script/`，韌體在 `src/`、`lib/`）：
- 格式：`ruff format script/`、`ruff check --fix script/`（設定在 `ruff.toml`）
- 型別：`mypy`（設定在 `mypy.ini`，`files = script`）。pyserial 沒有附型別資訊，
  已用 `[mypy-serial.*] ignore_missing_imports` 放寬；想真正檢查 serial 的用法就
  裝 `types-pyserial` 並移除那段。**刪掉 `mypy.ini` 不會停用 mypy**——編輯器的
  擴充套件仍會以預設值執行，要停用請關閉 VS Code 的
  `ms-python.mypy-type-checker`，或在 `.vscode/settings.json` 加
  `"mypy-type-checker.ignorePatterns": ["**/*.py"]`。

本 repo 沒有測試套件（host 端的驗證腳本都放在暫存目錄，未納入 repo）。

## Architecture

- `platformio.ini`：`esp32`（預設，`nodemcu-32s`）依賴 ESP32Servo、Adafruit PWM Servo Driver、stm32duino/VL53L7CX；`mega`/`uno` 僅保留設定，現有程式碼只能在 esp32 編譯。`[env] build_flags = -Iinclude` 讓 `lib/*` 也能 `#include "Config.h"`。
- **平台高度的三層上限**（排查「為什麼調不上去」時先看這裡，以目前尺寸計算）：
  `96.9`（舊的 40~140 伺服安全角度上限，放寬到 20~160 後已非瓶頸）→
  `101.67`（`computeMaxTilt()` 歸零：可達傾角不足 `KINEMATICS_TILT_MARGIN_DEG`
  的餘裕時回傳 0，`h` 指令會報「這個高度無法保持水平」）→
  `102.33`（機構硬極限 `maxHeight()`＝連桿與擺臂完全伸直成一直線，
  `sqrt((l1+l2)^2 - (lp-lb)^2)`，再高運動學無解）。下限則由伺服安全角度決定，
  20~160 對應約 20.1 mm。
- 容許值一律放 `Config.h`：伺服角度分成 `SERVO_RANGE_MIN/MAX_DEG`（機構工作範
  圍，運動學輸出與 `d` 指令用，`SERVO_CAL_DEFAULT` 的 minDeg/maxDeg 由它填）與
  `SERVO_HARD_MIN/MAX_DEG`（伺服物理極限，校正用的 `a` 指令與
  `ServoMotor::setAngle()` 的最終夾限、脈寬換算用）；平台高度為
  `PLATFORM_MIN/MAX_HEIGHT_MM`，由 `main.cpp` 的 `minUsableHeight()/
  maxUsableHeight()` 與運動學可達範圍取交集（作法與 `MAX_TILT_DEG` 相同）。
  **這些都是機構範圍，不等於伺服角度實際允許的範圍**——後者更窄，由
  `poseWithinServoRange()` 在下指令時實際檢查。另有運動學搜尋參數
  （`KINEMATICS_TILT_*`）與開迴路軌跡檢查的掃描解析度（`SWEEP_PHI_CHECK_STEP_DEG`、
  `RANGE_SCAN_*`）。
- `include/Config.h`：**全專案唯一的設定來源**（I2C 腳位：VL53L7CX 用 `Wire` SDA=22/SCL=21、PCA9685 用獨立的 `Wire1` SDA=18/SCL=19；VL53L7CX 參數與篩選門檻、感測器座標旋轉/翻轉、PCA9685 與伺服脈寬、伺服校正 `SERVO_CAL_DEFAULT`、平台機構尺寸、`MAX_TILT_DEG`、PID 預設增益等）。`src/main.cpp` 與所有 `lib/*` 都 include 它，不要在其他檔案重複定義常數。
- 資料流（`src/main.cpp` 的 `loop()`，`CONTROL_PERIOD_MS` 週期）：
  1. `lib/IRSensorArray`：透過 I2C 驅動 VL53L7CX，`readData()` 取得 4x4/8x8 的 `grid_strength`、`grid_dist`（無效區域為 0）與有效區域數；`changeResolution(4|8)` 切換解析度。`begin()` 回傳是否成功（`ready` 成員同步反映），**找不到裝置時只印訊息、不會卡住**（`fail()` 取代了原本會無限迴圈的 `halt()`——`main.cpp` 的 `tofReady` 為 false 時 `readData()`/`changeResolution()` 都是安全的 no-op，`setup()` 會自動把 `ballSource` 切到鏡頭）。
  2. `lib/BallPositionEstimator`：`estimate()` 回傳 `BallEstimate{valid, gridX, gridY, distMm, xMm, yMm}`。透過壓克力板量測時板子是鏡面、距離不可靠，所以改用「訊號強度區塊」：強度取 log10 → 去除單點鏡面尖峰（比 8 鄰居中位數高 `SPIKE_JUMP`）→ 背景取最低 1/8 的強度，門檻 = max(背景 + `RISE`, `MIN_PEAK`) → 取最大的 4 連通區塊（至少 `MIN_ZONES` 個區域）→ 強度加權重心；距離取區塊內加權平均。8x8 與 4x4 各一組參數（`Config.h` 的 `BALL_*_8X8/_4X4`）。`gridToMm()` 依 `TOF_FOV_DEG`（60°）與距離把格點換算成 mm，原點在感測器視野中心（+x 向右、+y 向下）。
  3. `main.cpp` 的 `sensorToPlatform()`：套用 `SENSOR_ROTATION_DEG` / `SENSOR_FLIP_X/Y`，轉成平台座標（mm）。
  4. `lib/BalanceController`：PID，**輸入 mm（與目標點的誤差）、輸出傾角度數**；kp=度/mm、ki=度/(mm·s)、kd=度/(mm/s)；輸出 `theta`（傾角）與 `phi`（往下傾的方向）。
  5. `lib/PlatformKinematics`：移植自 I-M-Robotics-Lab/Ball-Balancing-Robot 的三軸逆向運動學，`solveSpherical(theta, phi, h, modelDeg[3])` 與 `computeMaxTilt(h)`。
  6. `lib/ServoMotor`：透過 PCA9685（接在 `Wire1`，與感測器分開的匯流排）輸出 PWM，`setAngle(channel, angle)`。
  `main.cpp` 的 `modelToServo()` 依 `servoCal`（neutral/gain/offset/限幅）把模型角轉成伺服角。`maxTilt = min(運動學可達最大傾角, MAX_TILT_DEG)`。
  球位置來源（`BallSource`）跟上面的流程是正交的開關：預設紅外線陣列（步驟
  1~3），`i cam` 切到鏡頭（host 端 `script/camera_ball/` 二值化找形心、自己做
  像素→平台 mm 的透視校正後用 `e x y`/`e none` 持續推送），直接跳過步驟 1~3、
  從步驟 4 的 PID 開始；兩者共用同一份 `BalanceController`/運動學/伺服輸出，
  只有「球位置從哪裡來」不同。逾時沒收到 `e` 指令（`CAMERA_BALL_TIMEOUT_MS`）
  視為 host 斷線、強制球不在。
- 序列埠：`DATA,<N>,<N*N 個距離>,<gridX>,<gridY>` 供 `script/heatmap.py` 使用，**gridX/gridY 維持格點座標、無球為 -1**；指令列表輸入 `?` 查看。
- 序列埠另有 `STAT,mode,present,x,y,theta,phi,s1,s2,s3,kp,ki,kd,targetX,targetY,height,maxTilt,distMm,validZones,integX,integY,outAlpha,dAlpha,integLimit,hMin,hMax,servoMin,servoMax,orbitSettling,orbitAngle,bdelay1,bdelay2,bdelay3,ballSource`（每 `STAT_PERIOD_MS` 一次，不受模式限制；由 `main.cpp` 的 `printStat()` 輸出）。韌體不再週期性輸出人類可讀狀態列，指令回覆（`>>` 開頭）與 `s` 指令仍保留。**改欄位時 `script/heatmap.py` 的 `STAT_FIELDS` 要同步。**
- `script/heatmap.py`：moderngl（OpenGL 3.3）+ pygame 的監控 GUI，視窗可任意縮放（版面等比例縮放），配色為中性灰階加單一強調色。左側為資料流數值（感測器 → 位置估測 → PID → 伺服），中間為距離熱圖（色階依畫面內距離範圍自動調整）、球位置、傾斜方向與韌體訊息，右側分兩欄，為可調項（第一欄：解析度、自動/回水平、PID、濾波與積分；第二欄：目標點、高度、伺服角度與原點、指令輸入框、提示）與懸停提示。pyserial 背景執行緒收發並自動重連，顯示值一律以 STAT 為準。程式以 DPI-aware 啟動（避免 Windows 縮放造成模糊），啟動時偵測顯卡並在左下角顯示實際渲染的 GPU；用到內顯而系統有獨顯時會警示，`--gpu high` 可寫入 Windows 圖形偏好（`HKCU\Software\Microsoft\DirectX\UserGpuPreferences`）並重新啟動。GUI 內的 `SERVO_MIN_DEG/MAX_DEG` 需與 Config.h 一致。
- PID 濾波：`f 輸出α D的α 積分上限` 設定 `outputAlpha`/`dAlpha`/`integralLimit`（α 需在 (0,1]、上限 >= 0，不清除積分，不存 NVS，重開機回到 `Config.h` 預設）。
- 伺服原點校正：`d a1 a2 a3` 直接設定三顆伺服的實際角度（不加 offset，限制在各自的 `minDeg~maxDeg`，進入「直接角度」模式、自動平衡暫停）；`o` 把目前的 `d` 角度寫入為水平原點（`offset = 角度 − neutral`，存進 ESP32 的 NVS 並在開機時載入，斷電保留；只在直接角度模式且 PCA9685 有連線時允許）；`o r` 還原成 `Config.h` 的 `SERVO_CAL_DEFAULT` 並清除儲存值。`l`（回水平）與自動平衡都以 `neutral + offset` 為水平角度。GUI 的「伺服角度與原點」卡片對應這三個指令（寫入原點要在 3 秒內按兩次確認）。
- 開迴路驗證模式（不讀球位置，沒接感測器也能跑）：`w 傾角 週期` 是圓錐傾斜掃掠
  （固定傾角、`phi` 以固定角速度繞圈，球會沿盤緣繞行），用來在調 PID 之前確認
  運動學、伺服方向與座標系符號；`v 振幅 週期` 是高度振盪（`theta=0`，高度走正
  弦），用來確認伺服是否快得足以把球彈起來。兩者都在 `loop()` 裡用 `millis()`
  算參考值（不經由 host 送指令，避免佔用已接近上限的序列埠頻寬），`l` 可離開。
  參數與週期下限在 `Config.h` 的 `SWEEP_*` / `HOP_*`；下指令時會用
  `poseWithinServoRange()` 檢查整段軌跡都不會被伺服角度上下限夾限。
  `applyTilt()` 會把實際送出的高度交給 `IRSensorArray::setHeight()`，所以振盪
  期間 ToF 的距離篩選窗會跟著平台走，離開振盪時自動還原。
- 閉迴路球繞圈（`q 半徑 週期`，需 `USE_IR_SENSOR`）：不是新控制器，沿用
  `MODE_BALL` 的 `BalanceController`，只是把目標點從固定的 `(targetX, targetY)`
  換成繞著它轉動的函式（圓心仍是 `targetX`/`targetY`，可用 `g` 指令隨時移動，
  即使繞圈中也可以；`q` 指令不會改寫這兩個全域變數，只在 `loop()` 裡算出當下
  應該餵給 PID 的瞬時目標點，語意與 `MODE_HOP` 讓 `height` 維持基準值相同）。
  `BalanceController::update()` 的微分項取球的「量測值」變化、不是目標點的變
  化，所以移動目標點不會有微分項暴衝；延遲只來自既有的 `CONTROL_PERIOD_MS`
  控制迴圈，沒有額外引入大延遲。半徑上限與週期下限（`ORBIT_MAX_RADIUS_MM` /
  `ORBIT_MIN_PERIOD_S`）都只是保守的起始猜測，沒有機構上的限制，需要上機測試
  調整。
- `script/camera_ball/`：host 端的鏡頭球位置追蹤套件（720p30fps USB 攝影機，
  跟 ToF 完全獨立、可切換的另一種球位置依據），不依賴 pygame/moderngl，只用
  opencv-python + pyserial，避免跟 `heatmap.py` 的重量級 GUI 依賴耦合在一起。
  `tracker.py`：開攝影機（`CAP_PROP_FOURCC` 必須設 MJPG 才能拿到真正 30fps，
  驅動預設的 YUYV 在這台 dev 機器上實測只給 10fps）、預設關閉自動對焦/白平
  衡、**保留自動曝光**（`BallTracker` 建構子的 `disable_autofocus`/
  `disable_auto_exposure`/`disable_auto_wb`，`__main__.py` 的
  `--keep-autofocus`/`--disable-auto-exposure`/`--keep-auto-wb`；
  `--focus`/`--exposure` 可指定手動值）。對焦/白平衡預設關閉的理由不變
  （對焦呼吸、色溫飄移是依賴固定色相二值化的雜訊來源）；**自動曝光原本也
  預設關閉，這次改成預設保留**——使用者問「如果自動曝光不影響彩度則預設
  啟用」，實測這台 dev 機器的鏡頭（Microdia，靜態場景，連續 60 幀取中央
  patch 的 HSV 平均值）：自動曝光下色相 std 僅 0.83 度（幾乎不動，明度本身
  在合理範圍內浮動 std 10.6 不影響色相），但隨便指定一個手動曝光值（沿用
  之前在另一顆鏡頭上測過的 150）反而讓畫面整個過曝死白、飽和度歸零、色相
  變成沒有意義的 0——手動曝光值沒有通用解，因鏡頭/光源而異，自動曝光做得
  不差時反而比瞎猜的手動值更安全。實測這台 dev 機器的鏡頭：`CAP_PROP_
  AUTOFOCUS` 不支援（固定焦距鏡頭本來就沒有可關的對焦馬達，`set()` 回傳
  False，只印警告不中斷）；`CAP_PROP_AUTO_EXPOSURE` 以 `1`=手動／`3`=光圈
  優先（自動）的 V4L2 整數慣例有效（不是舊版 OpenCV/其他 backend 常見的
  `0.25`/`0.75` 浮點慣例，`_apply_manual_controls()` 兩種都試）；
  `CAP_PROP_AUTO_WB` 也可正常關閉。依色相（hue）+ 飽和度/明度下限二值化
  （`color.py` 的 `ColorProfile`
  設定目標色相，不是單純灰階亮度門檻——實測背景比目標物亮時單純亮度門檻會
  選錯，色相對這種情況更穩健），找最大的合格輪廓用影像矩算形心。`color.py`：色相設定的存檔/讀檔，
  跟下面的幾何校正是分開的兩個檔案（`color.json`/`calibration.json`），換球
  顏色或光源不需要重做位置校正、反之亦然。位置校正有兩種，由
  `--calibration-method {points,depth}` 選（`Calibration`/`DepthCalibration`
  都實作同一個 `calibrated`/`to_platform_mm(det)` 介面，`__main__.py`/
  `worker.py` 不用分別判斷型別）：`calibration.py`（預設）：像素→平台 mm
  的透視變換（homography，`cv2.findHomography`，至少 4 組對應點），校正點
  用的 mm 座標要跟既有的 `g`/`t` 指令同一套（盤面中心為原點），這樣鏡頭量
  到的位置才能直接接上現有的 PID/目標點邏輯；校正完成後韌體不再對鏡頭來源
  套用 `SENSOR_ROTATION_DEG`/`SENSOR_FLIP_X/Y`（那是給 ToF 座標用的，鏡頭的
  透視校正已經做完全部的座標轉換）。`depth_calibration.py`：只需要 1 個參考
  點——把球放在平台中心、量一次鏡頭到球的垂直距離，用針孔相機的相似三角形
  關係（`diameter_px * distance_mm / ball_diameter_mm` 反推焦距像素值）反推
  深度，再用深度把像素位置換算成平台 mm；比多點校正省事（不用在圓形平台上
  標定、測量多組精確 x/y 座標），但精確度較差，**假設鏡頭垂直架在平台正上
  方**，鏡頭角度沒有完全垂直、或偵測到的球輪廓大小有雜訊，都會直接變成深度
  誤差（連帶讓 x/y 也錯，因為兩者共用同一個深度值）；球的真實直徑（預設
  40mm 標準乒乓球）量不準也會線性反映到誤差上；x/y 方向的翻轉/旋轉
  （`flip_x`/`flip_y`/`rotation_deg`）要上機移動球確認，不是校正過程自動
  推出來的，跟 ToF 的 `SENSOR_ROTATION_DEG`/`SENSOR_FLIP_X/Y` 是類似的事後
  校正手段。`Calibration`/`DepthCalibration` 都另外實作 `to_pixel(x_mm,
  y_mm)`（`to_platform_mm()` 的反方向），給畫面上標註「理論座標」（PID 的
  固定目標、繞圈的瞬時目標，不是偵測到的球）用——這類點沒有實際偵測到的物
  件可以量視覺直徑反推深度，`DepthCalibration.to_pixel()` 改用校正當下記錄
  的 `reference_distance_mm` 當深度基準，假設目標點跟校正用的球一樣躺在平
  台表面；這個欄位是後來加的，舊版（這之前）存的 depth 校正檔沒有這個值，
  `to_pixel()` 會丟例外要求重新校正，`to_platform_mm()`（球偵測本身用的）
  不受影響。`serial_link.py`：跟 `heatmap.py` 功能
  類似但獨立實作的最小序列埠橋接（`find_port()` 偵測邏輯相同，見該函式說
  明），送 `i cam`/`i ir` 切換來源、`e x y`/`e none` 持續推送偵測結果。
  `__main__.py`：`python -m camera_ball`（在 `script/` 目錄下執行）的 CLI，
  `--pick-color` 進互動選色（在預覽視窗點一下球、即時看遮罩效果，SPACE 確
  認存檔）、`--calibrate` 進互動式位置校正（把球放到已知 mm 座標、按 SPACE
  記錄），兩者都沒做過時會在啟動時自動觸發；追蹤與兩種校正期間都同時開三個
  預覽視窗（`camera_ball raw`/`mask`/`annotated`：原始畫面、二值化後的遮
  罩、標註出算出的球位置），方便確認偵測對不對。其餘參數見 `--help`。
  **獨立執行時一次只能有一個程式佔用序列埠**（見下方 `heatmap.py --camera`
  的整合方式，避免這個限制）。`viz.py` 的 `Trail` 類別：記錄最近
  `trail_seconds` 秒內偵測到的像素位置，`draw()` 把軌跡畫成漸層線段（愈新愈
  粗愈偏綠、愈舊愈細愈偏藍），同時疊在 raw/mask/annotated 三個視窗上，不是
  只標當下一個點——這是因為單看當下一幀的圈很難判斷偵測隨時間有沒有跳動
  /漂移，軌跡能直接看出這件事。`worker.py` 的 `CameraWorker`：背景執行緒版
  的追蹤迴圈，見下面 `heatmap.py --camera` 的整合說明。
- `script/heatmap.py --camera <裝置>`：單一指令同時啟動 GUI 監控與鏡頭球位置
  追蹤，解決「`camera_ball` 獨立執行時會跟 `heatmap.py` 搶序列埠」的限制
  ——做法是把兩者合併成同一個 Python 行程：`CameraWorker`（`worker.py`）在
  背景執行緒跑鏡頭擷取/偵測（可選即時預覽，使用上面的 `Trail`），只把結果
  寫進執行緒安全的 `CameraState`，**完全不開自己的序列埠**；真正送
  `e x y`/`e none` 給韌體的是 `App.poll_camera()`，透過 `heatmap.py` 原本
  就有的那條 `SerialLink`，所以整個行程從頭到尾只有一條序列埠連線。`C` 鍵
  切換 `App.camera_active`（本地開關，決定要不要送）並送 `i cam`/`i ir`；
  `poll_camera()` 依 `--camera-rate`（預設 30Hz）節流，用新增的
  `SerialLink.send_quiet()`/`DemoLink.send_quiet()`（跳過訊息紀錄，一般
  `send()` 每次都寫 log，30Hz 會洗版）送出。顏色/位置校正不在這裡做，第一
  次使用請先單獨跑一次
  `python -m camera_ball --pick-color --calibrate --dry-run`
  （`--dry-run` 不開序列埠，可以跟 `heatmap.py` 同時執行）。`--demo
  --camera` 也支援（`DemoLink` 的 `i`/`e` 處理本來就有，見更早的開發歷程），
  可以在沒有 ESP32 時只測鏡頭+GUI 的接線。已知限制：cv2 的視窗（Qt
  backend）在背景執行緒建立，行程結束時偶爾會印
  `QObject::killTimer: Timers cannot be stopped from another thread`
  的警告——實測不影響功能（純 cosmetic，猜測是 Qt 全域狀態在直譯器關閉時的
  清理時機問題，不是視窗銷毀順序造成的，因為已經把 `cv2.destroyWindow()`
  移到建立視窗的同一個執行緒呼叫過，警告仍然出現）。`App.update_camera_
  target()`（`poll_camera()` 每幀呼叫）算出目前的目標點（平台 mm）——
  `MODE_BALL` 是固定的 `(tx, ty)`，`MODE_ORBIT` 是會隨 STAT 的
  `orbit_angle`/`orbit_settling` 移動的瞬時點，邏輯跟 `center()` 畫 ToF 熱
  圖目標十字的既有程式碼共用（只是不必換算成格點座標），算完呼叫
  `CameraWorker.set_target()`；worker 的預覽迴圈用 `calib.to_pixel()`（見
  上面 camera_ball 的說明）換算回像素座標，畫在 `camera_ball annotated`
  視窗（只有這個視窗，不包含 raw/mask，跟球的軌跡/偵測圈分開顯示）。不受
  `camera_active` 影響——即使目前是 IR 來源在驅動 PID，目標點本身跟來源
  無關，鏡頭預覽照樣可以疊出來對照。
- 韌體端的 `BallSource`（`i`/`e` 指令）：`i ir`/`i cam` 切換 `main.cpp` 的全域
  `ballSource`，`e x y`/`e none` 更新 `camBall`（已是平台座標，不再經過
  `sensorToPlatform()`）。`loop()` 在算 `present`/`px`/`py` 時依 `ballSource`
  二選一，之後 PID/運動學/伺服輸出完全共用同一條路徑，不分來源。逾時
  （`CAMERA_BALL_TIMEOUT_MS`，只在沒收到任何 `e` 指令、不論有沒有偵測到球時
  計算）沒收到新的 `e` 指令視為 host 斷線，強制球不在，避免卡在最後一次
  「有球」的狀態。IR 感測器的讀取/估測（`irBall`、DATA 熱圖輸出）在
  `ballSource` 為鏡頭時仍然照常執行，只是不會被拿去餵 PID——切回 `i ir`
  可以立即恢復，不需要重新初始化感測器。`setup()` 找不到 VL53L7CX 時
  （`tofReady = false`）會自動把 `ballSource` 設成鏡頭，因為 IR 來源在沒有
  感測器時只會永遠回報「球不在」，沒有理由還留在那個來源。
- `test/raw.cpp`：獨立的感測器原始資料測試程式（不屬於主 build）。

## 開發歷程

- 2026-10-16：建立 CLAUDE.md，記錄專案架構與建置指令；新增工作規則（中文回覆、開發前閱讀本檔、開發歷程記錄於此）。
- 2026-10-16：新增「專案介紹」章節，記錄平衡球平台的系統架構與資料流（紅外線感測陣列 → 球位置 → 平台傾斜角度 → 三顆馬達角度 → 伺服馬達控制）。
- 2026-10-16：搭出程式骨架，把 5 階段資料流拆成對應模組：新增 `include/Config.h`（共用設定/腳位/參數，皆為 TODO 佔位值）、`lib/IRSensorArray`、`lib/BallPositionEstimator`、`lib/BalanceController`（PID）、`lib/PlatformKinematics`（逆向運動學，暫用簡化近似公式）；補上原本缺少的 `lib/ServoMotor/ServoMotor.h`（並把檔名從 `servoMotor.h` 改成與 `#include "ServoMotor.h"` 大小寫一致的 `ServoMotor.h`，避免在大小寫敏感的檔案系統上編譯失敗）；`src/main.cpp` 串接整條 pipeline（讀取感測 → 算球位置 → PID 算傾斜角 → 逆向運動學算三馬達角度 → 輸出到伺服馬達）。所有演算法目前都是可編譯執行的佔位邏輯，待確認硬體規格（感測器型號/佈局、平台機構幾何）後逐一替換成正確實作。
- 2026-10-16：確定實際感測器為 **VL53L7CX**（ST 的 8x8 多區域 ToF 測距感測器，I2C 介面），取代目前 `lib/IRSensorArray` 骨架假設的「多顆類比紅外線感測器」設計。待辦事項：
  - `lib/IRSensorArray` 需改寫為透過 I2C 讀取 VL53L7CX 的 8x8（64 點）距離矩陣，`Config.h` 的 `IR_SENSOR_COUNT`/`IR_SENSOR_PINS` 腳位設計需移除/替換成 I2C 腳位設定。
  - `lib/BallPositionEstimator` 的加權平均佔位演算法需重新設計，改成基於 8x8 距離矩陣估算球位置。
  - 參考的 `stm32duino/VL53L7CX` repo 是 STM32 平台專用，esp32 環境不能直接用，需另找/自製 ESP32 相容的 driver（或改包 ST 官方 ULD C driver）。
- 2026-10-16：改寫 `lib/IRSensorArray`，改為透過 I2C 驅動 VL53L7CX（8x8=64 區域 ToF 測距）：
  - 查證結果：`stm32duino/VL53L7CX` library 底層只用 `TwoWire`/`pinMode`/`digitalWrite`/`delay()` 等標準 Arduino API，沒有呼叫任何 STM32 HAL 函式，所以雖然 `library.properties` 的 `architectures` 只標示 STM32/SAM，實際上可以在 ESP32（Arduino core）上編譯運作。因此**更正**前一則記錄裡「該 library 不能用在 ESP32，需另找/自製 driver」的結論；改為直接把它加進 `platformio.ini` 的 `esp32` 環境 `lib_deps`（用 GitHub URL `https://github.com/stm32duino/VL53L7CX.git` 引入，避開 PlatformIO 註冊表 library 名稱比對問題）。
  - `Config.h`：移除 `IR_SENSOR_COUNT`/`IR_SENSOR_PINS`，改為 `TOF_I2C_SDA_PIN`/`TOF_I2C_SCL_PIN`/`TOF_I2C_FREQ_HZ`/`TOF_LPN_PIN`/`TOF_I2C_RST_PIN`/`TOF_RANGING_FREQUENCY_HZ`（皆為 TODO 佔位值，待依實際接線調整；LPN 是感測器電源致能腳位，大多數模組都會接出）。
  - `IRSensorArray` 類別名稱保留（維持 pipeline 其他模組介面相容），但內部已改為包裝 `VL53L7CX` 物件：`begin()` 初始化 I2C 與感測器（解析度設為 8x8、設定更新頻率、開始量測），`update()` 檢查資料是否就緒並讀取 `VL53L7CX_ResultsData`，`count()` 回傳 64，`reading(index)` 回傳該區域距離（mm），新增 `readingValid(index)` 回傳該區域量測是否有效（`target_status` 為 5 或 9）。
  - **尚未處理**：`lib/BallPositionEstimator` 目前仍假設感測器均勻分布在圓周上（用索引算角度、讀值當權重做加權平均），對 8x8 距離矩陣來說已經不合理，下一步需要重新設計成依 8x8 區域網格與 `readingValid()` 來估算球位置。
  - 因為目前環境沒有安裝 PlatformIO CLI，這次改動**未實際編譯驗證**，之後建議在有 `pio`/VS Code PlatformIO 擴充套件的環境跑一次 `pio run -e esp32` 確認。
- 2026-10-22：用 mock 資料檢查整條 pipeline（`pio run -e esp32` 編譯成功；另在 host 端用 g++ 搭配假的 Arduino/Wire/VL53L7CX/PCA9685 mock，編譯真實的 `src/main.cpp` 與全部 `lib/*`，餵模擬的 4x4/8x8 感測器畫面、序列埠指令與簡易球滾動模擬，共 135 項檢查，134 通過）。測試腳本放在暫存目錄，未納入 repo。結論與已知問題：
  - 正常：伺服校正與 PCA9685 計數值換算、逆向運動學（最大傾角範圍內全方向可解、極端姿態回傳 false 而非 NaN）、PID 方向（球在 +X → phi=180）與限幅/抗積分飽和、無球時輸出衰減回水平、雜訊/無效畫面不產生 NaN 或超出伺服上下限、4x4↔8x8 切換、全部序列埠指令（含錯誤格式）、閉迴路模擬方向正確且收斂。
  - **已知問題（座標系）**：`BallPositionEstimator` 輸出的是「格點索引」（4x4 為 0~3、原點在感測器左上角），但 `main.cpp` 直接把它當 mm、以 (0,0) 為目標點餵給 PID。結果球在盤面正中央時也會讓平台傾斜（實測約 0.7 度），且 kp 的單位（度/mm）與輸入單位（格）不符。需在 estimator 或 main 加上「格點→mm」換算（格距）並把原點移到盤面中心。
  - `Config.h` 目前沒有被任何模組使用（腳位仍是舊的 LEDC/類比設計），與實際的 PCA9685 + VL53L7CX 接線不一致；本檔「Architecture」章節描述的模組介面（`update()/reading()`、`computeServoAngles()`、LEDC `ServoMotor`）也已過時，與現行程式不符。
  - `IRSensorArray::halt()` 在感測器偵測不到時會無限迴圈（開機卡死，需靠接線檢查）；邊角的球位置估測有往中心偏的偏差（約 0.35 格）。
- 2026-10-22（修改）：依 mock 檢查結果修正並整合設定：
  - `BallPositionEstimator` 改版：介面改為 `estimate(strength, dist, N, validCount) → BallEstimate`；改用 3 點 log 拋物線求次格點位置，邊緣峰值改用同側三點外推（原本的邊界複製補值會把邊角的球往外推約 0.35~0.47 格，現在 mock 高斯模型下邊緣誤差 ≤0.035 格、內部 ≤0.01 格；3% 雜訊下平均 0.03 格、最差 ~0.28 格）。新增格點→mm 換算（`TOF_FOV_DEG`/N 為每格視角，乘上球附近加權平均距離），輸出以視野中心為原點的 `xMm/yMm`，PID 輸入與目標點 `g x y` 都改為以盤面中心為原點的 mm。
  - 先前「球在中心仍傾斜 0.7 度」的原因：不是伺服 offset，而是座標原點在格點 (0,0) 角落而非盤面中心，PID 把中心位置當成誤差；另外當時測試把球放在 (3.5,3.5)，那其實已超出 4x4 格（中心是 1.5），0.7 度是被高估的數字。修正後球在中心時估測為 (0,0) mm，傾角 0.008 度（殘留為前一次位置累積的積分，`r` 指令可重置）。伺服 offset 本身沒有問題（水平時 90 / 85.5 / 86 度）。
  - PID 單位對齊：輸入 mm、輸出度，增益預設值改由 Config.h 提供（`PID_KP/KI/KD` 改成原本類別內的實際值 0.12/0.01/0.06，`PID_OUTPUT_ALPHA`、`PID_D_ALPHA`、`PID_INTEGRAL_LIMIT_DEG`），`p` 指令與狀態列標明單位。
  - 所有模組改用 `Config.h`：I2C 腳位（SDA=22、SCL=21，PCA9685 與 VL53L7CX 共用）、VL53L7CX 位址/頻率/篩選門檻/LPn、PCA9685 位址與脈寬、機構尺寸、伺服校正、控制週期等；移除 `IRSensorArray.h` 的 `#define` 與 main.cpp 的重複常數。`MAX_TILT_DEG`（15 度）現在會與運動學可達範圍取小（原本實際為 16.3 度）。`platformio.ini` 新增 `-Iinclude`，否則 `lib/*` 找不到 Config.h。
  - 驗證：`pio run -e esp32` 成功、無警告；host 端 mock 測試 1137 項全數通過（含估測器真值比對、雜訊、mm 換算、閉迴路球滾動模擬收斂到中心）。
  - 仍待處理：`TOF_FOV_DEG`、感測器安裝方向與 `SENSOR_FLIP/ROTATION`、實際訊號形狀（目前以高斯球模擬）、PID 增益都需上機校正；`IRSensorArray::halt()` 找不到感測器時仍會無限迴圈。
- 2026-10-22：更正 `TOF_FOV_DEG` 為 60（VL53L7CX 單邊 60°x60°、對角約 90°；先前誤用 45°，會讓 mm 換算偏小約 25%）。
- 2026-10-22：整理 git（3 個 commit：設定集中化、估測器 mm 化、文件）。新增 `STAT` 遙測行（`main.cpp` 的 `printStat()`、`Config.h` 的 `STAT_PERIOD_MS`），並重寫 `script/heatmap.py` 為 moderngl/OpenGL 的可縮放 GUI（左：資料流數值；右：可調項按鈕與提示；pyserial 背景執行緒收發；`--demo` 模擬模式；`--snapshot` 截圖）。新增 `script/requirements.txt`。驗證：用 pygame 事件模擬 19 項點擊/鍵盤/滾輪/縮放操作，確認各按鈕送出正確指令；把 host 端編譯的真實韌體輸出（DATA/STAT）餵給 GUI 解析器，格式吻合；韌體 mock 測試 1137 項與 `pio run -e esp32` 皆通過。已知注意：4x4 / 60 Hz 時 DATA 約 8 KB/s，加上 STAT 與狀態列已接近 115200 baud 上限（約 11.5 KB/s），若序列埠出現延遲/掉資料，考慮降低 4x4 頻率、提高 baud（需同步改 `SERIAL_BAUD`、`monitor_speed`、heatmap `--baud`）或移除人類可讀狀態列。GUI 尚未在真實硬體上驗證。
- 2026-10-22：移除週期性狀態列（改由 STAT/GUI 顯示）；src/include/lib 註解精簡為 Google 風格；`heatmap.py` 改版：單一強調色的扁平卡片版面、熱圖色階自動調整、Google 風格 docstring（4 格縮排，以 ruff 排版）。模糊的原因是 Windows 縮放 175% 下程式非 DPI-aware 被系統放大（本機只有一張 RTX 4060，並非用錯顯卡），已改為 DPI-aware 並依縮放比例決定初始視窗大小；另加入顯卡偵測、GL 渲染器顯示與 `--gpu` 選項。驗證：21 項 GUI 互動測試、顯卡函式測試、韌體 mock 測試 1136 項與 `pio run -e esp32` 通過；`--gpu high` 的寫入與重新啟動流程只測了登錄檔讀寫函式，未實際執行。
- 2026-10-22：PCA9685 偵測不到時不再讓韌體卡死（原本 `setup()` 印出 `PCA9685 initialization failed!` 後無限迴圈，導致感測器與 `loop()` 都不執行、heatmap 收不到資料）。現在只警告並停用伺服輸出（`servoReady`），感測、估測、PID 與 STAT/DATA 照常輸出，`s` 指令會顯示伺服驅動狀態；`ServoMotor::begin()` 失敗時會將 `initialized` 設回 false。注意：沒接 PCA9685 時 GUI 的伺服角度是「若有接會送出的值」，並未真的輸出。host mock 測試新增「PCA9685 缺席」情境（共 1146 項），模擬球訊號峰值改為 900 以符合 `TOF_FILTER_MAX_STRENGTH`=1000。
- 2026-10-22：修正 `heatmap.py` 崩潰：文字貼圖快取超過上限時在繪製途中釋放貼圖，造成本幀已排入的文字失效而拋出 `InvalidObject`（8×8 每幀有 64 個變動數字，更容易觸發）。現在只在幀開頭整理快取，上限提高到 4000（電腦端顯示記憶體，與 ESP32 無關）。另外：視窗失焦時清除按住連發狀態、序列埠寫入加 0.5 秒逾時、傾斜測試角度與平台高度（`HEIGHT_MIN_MM/MAX_MM`，需與機構尺寸一致）限制在有效範圍、崩潰時寫入 `script/heatmap_crash.log`（已 gitignore）。PCA9685 偵測不到時韌體不再卡死。已知：PID 增益每次調整韌體都會清除積分（`p` 指令的既有行為）。
- 2026-10-22：用實體裝置（COM4，暫時上傳含原始資料輸出的診斷韌體，測完已還原成正式版）調查「8×8 沒有資料」：序列埠與 GUI 解析皆正常（`DATA,8` 68 欄位完整），資料全為 0 是因為感測器在 8×8 下幾乎不回報目標。實測感測器視野內有約 4~13 cm 的近距離表面，4×4 偵測率約 76%，8×8 僅約 3~4%（多數區域狀態碼 255＝無目標）。排除項目：積分時間 10~50 ms 無改善、開機直接用 8×8 結果相同（非切換流程問題）。另外 8×8 的 `signal_per_spad` 約為 4×4 的 5~30 倍（中位數約 5000~30000 vs 約 900~1400），目前 `TOF_FILTER_MAX_STRENGTH`=1000 即使偵測到也會被濾掉；`TOF_FILTER_MIN_DISTANCE`=50 也會濾掉更近的目標。結論：此安裝距離請用 4×4；要用 8×8 需拉高感測器或重新驗證偵測距離，並依解析度分別設定強度上限。GUI 在沒有有效區域時顯示「沒有有效區域」提示。
- 2026-10-22（更正）：先前「8×8 近距離偵測不到、是感測器限制」的結論**不正確**。真正原因是 VL53L7CX 的銳化（sharpener，預設約 14%）把互相重疊的近距離目標（壓克力板與球靠得很近）標成狀態碼 12（被另一個目標模糊）而被篩選丟棄；8×8 區域更小、重疊更嚴重，所以幾乎全滅。實測（COM4，暫時上傳可即時調參與輸出所有目標的診斷韌體，測完已還原）：銳化 0% 時 4×4 近距離目標有效率 45%→99%（16/16 區域）、8×8 6%→100%（64/64 區域），各區域距離標準差約 1~1.5 mm；積分時間、解析度切換流程、串擾邊限皆非主因。已在 `Config.h` 新增 `TOF_SHARPENER_PERCENT = 0` 並於 `IRSensorArray::begin()` 設定（切換解析度後設定會保留）。
  - 現場量測（感測器在壓克力板下方、乒乓球在板上正中心）：有球與無球的距離分布幾乎相同，球只讓中間幾格增加約 10~40 mm；邊緣與四角有穩定的強反射（無球時 8×8 角落約 19~28 mm、強度 1 萬~3 萬 kcps/spad），經使用者確認是**實體障礙物擋住視野**（不是可抵銷的反射），需把感測器裝高或移開障礙，使 60°×60° 視野內只剩壓克力板。目前估測器以訊號強度找峰值，會被邊緣強反射拉偏（球在中心時 4×4 估到約 (0.38, 1.91)，中心為 (1.5, 1.5)）。
  - 待辦/建議：感測器裝高後重測（驗收標準：無球時邊緣區域距離應大於中心、無強度 >1000 的熱點）；軟體只能做「區域遮罩」（無球時找出被障礙擋住的區域並標為無效，避免估測被拉偏）；被擋住的區域球仍然看不到，所以有效偵測範圍會小於整塊壓克力板。背景相減對被擋住的區域無效。
- 2026-10-23：PCA9685 改接獨立的 I2C 匯流排（`Wire1`，SDA=18、SCL=19），VL53L7CX 維持在 `Wire`（SDA=22、SCL=21）。`Config.h` 的 `I2C_SDA_PIN/I2C_SCL_PIN/I2C_FREQ_HZ` 拆成 `TOF_I2C_*` 與 `SERVO_I2C_*`；`ServoMotor` 建構子新增 `TwoWire& bus`（預設 `Wire1`），探測與 `begin()` 都改走該匯流排；Adafruit 函式庫內部再呼叫的 `Wire1.begin()` 在匯流排已啟動時只會警告、不會改變腳位。host mock 測試新增「雙匯流排」情境（腳位/時脈正確、伺服匯流排失效時感測器照常輸出，共 1155 項），`pio run -e esp32` 通過。**需要實體接線配合：PCA9685 的 SDA 接 GPIO18、SCL 接 GPIO19，並與 ESP32 共地；尚未用實體 PCA9685 驗證。**
- 2026-10-23：GUI 的「傾斜測試」改為「伺服角度與原點」：三顆伺服各一組 +/-（步進 0.5°/1°/2°，滾輪與按住連發可用，限制在 `SERVO_MIN_DEG~SERVO_MAX_DEG`），調整時送 `d`；「寫入原點」（需直接角度模式，3 秒內再按一次確認）送 `o`，「還原」送 `o r`。韌體新增 `d`、`o` 指令與開機載入（見上方「伺服原點校正」）。傾斜指令 `t` 仍可從指令輸入框使用。host mock 測試新增 `Preferences` 與 d/o 情境（共 1177 項）、GUI 互動測試 33 項、短版隨機測試通過；`pio run -e esp32` 通過。**尚未用實體 PCA9685 驗證**：原點寫入的實際儲存與斷電保留需接上馬達後確認。
- 2026-10-23：開機預設改為「回水平、不自動平衡」：`setup()` 套用已儲存的原點後停在水平（`MODE_TILT`、θ=0），即使視野內有球也不會動，要輸入 `r`（或 GUI 的「自動平衡」）才開始 PID；`Config.h` 新增 `AUTO_BALANCE_AT_BOOT`（預設 false，設 true 則開機直接自動平衡）。GUI 的 `--demo` 模擬器同步改為開機水平。host mock 測試更新為 1180 項。
- 2026-10-23：反轉伺服輸出方向（正向角度原本使連桿向下）：只把 `Config.h` 的 `SERVO_CAL_DEFAULT` 三顆伺服的 `gain` 從 +1 改成 −1（`伺服角度 = neutral + gain × (模型角 − 水平模型角) + offset`），運動學（`PlatformKinematics`）完全沒動，水平時模型角差為 0，所以水平原點與已儲存的 offset 都不受影響。`d` 直接角度指令與 GUI 的伺服角度仍是實際的伺服度數（正向＝連桿向下，未反轉）。只用 host 假 PCA9685 輸出驗證（未動實體裝置、未上傳）：t 5 0 時腳 2 伺服 −8.03°、腳 1/3 各 +4.29°（原本相反）；在整個可達範圍內伺服角度 = neutral − (模型角 − 水平) + offset 且都在上下限內；假 PWM 計數與角度吻合；原點寫入/回水平不變；對照實驗確認 gain=+1 時新測試會失敗。host mock 測試共 1204 項。**上傳後請先用小角度實機確認方向，再放心使用。**
- 2026-10-23：球偵測改為「強度區塊」演算法（取代 log 拋物線峰值）。實測壓克力板是鏡面：軸心附近單一區域有 10^4~10^5 kcps/spad 的尖峰、其餘很弱，距離受 range-walk 影響不可靠且不隨球變化；球（漫反射）則是一片明顯的強度區塊（8x8 約 10^3.1~10^3.9）。感測器已架高、框架不在視野內。
  - `BallPositionEstimator` 重寫（見上方 Architecture）；`Config.h` 新增 `BALL_SPIKE_JUMP/RISE/MIN_PEAK/MIN_ZONES`，8x8 與 4x4 分開（4x4 `MIN_PEAK`=2.7：空板子去除尖峰後最強 10^2.54，球最弱區域 10^2.88；8x8 為 2.9）。強度篩選放寬（`TOF_FILTER_MAX_STRENGTH`=1000000、`MIN_DISTANCE`=10），尖峰交由估測器處理。
  - 驗證（實機 COM4，暫時上傳診斷韌體，馬達只在原點 ±10° 內、不自動平衡）：空板子水平與 7 種傾斜姿態共 8x8 138 幀、4x4 270 幀皆無誤報；球在中心 8x8 28/28 幀偵測到、位置 (3.34, 4.23) 標準差約 0.01 格，4x4 72/72 幀、(1.45, 2.00)。實錄幀用 host mock 重播（共 204 項測試通過），`pio run -e esp32` 通過。
  - 撤回：先前說「xtalk margin 可能有用」不對（那是校正前蓋很近的玻璃用的，板子在約 50 mm 外沒效果）。
  - 已知/待辦：球在板子正中央時估測不在視野中心（8x8 約 (3.34, 4.23)、4x4 約 (1.45, 2.00)；感測器軸心與板中心有偏移），需用目標點 `g x y` 校正；球偏離中心時的方向/比例尚未實機驗證（球在板上不要傾斜）；mm 換算用的距離有 range-walk 偏差，比例只是近似；感測器位置變動後要重驗門檻。開發板目前可能仍是診斷韌體，請自行上傳正式版。
- 2026-10-23：`Config.h` 的 `SENSOR_FLIP_X` 改為 true（X 軸方向反了）。GUI 熱圖是感測器座標、`phi` 是平台座標，所以箭頭改為反向套用旋轉/翻轉後再畫；`heatmap.py` 新增 `SENSOR_ROTATION_DEG/FLIP_X/FLIP_Y` 常數，**需與 Config.h 一致**。尚未實機確認 X 方向。
- 2026-10-23：GUI 的「PID 增益」與「目標點與高度」卡片新增步進按鈕（與伺服卡片一致，按一下循環切換）：PID 的 Kp/Ki/Kd 共用步進 0.001/0.01/0.1（預設 0.01），目標點與高度為 0.1/0.5/1/2/5 mm（預設 1，行為不變）。只用 `--demo --snapshot` 檢查版面，未做點擊測試。
- 2026-10-26：GUI 新增「濾波與積分」卡片，可調輸出 α、D α、積分上限（步進 0.01/0.05/0.1/0.5）。韌體新增 `f` 指令，STAT 尾端新增 `outAlpha,dAlpha,integLimit` 三欄（`STAT_FIELDS` 已同步）。右側欄改為兩欄、左欄縮窄（設計尺寸 1500x760）。驗證：`pio run -e esp32` 通過、host mock 測試通過、GUI 互動測試 38 項通過（含新卡片）；`f` 指令尚未用實體裝置驗證。
- 2026-10-27：開發環境從 Windows 換到 Linux 後，`heatmap.py` 抓不到開發板（原本的 COM4）。查明原因：裝置本身的權限沒問題（CH340，`/dev/ttyUSB0`，核心預設給 `crw-rw-rw-`，不需加入 `dialout` 群組）；問題在 `find_port()` 的自動偵測——(1) 關鍵字只比對 `"USB-SERIAL"`（含連字號），但 Linux 下 pyserial 對 CH340 回報的描述是 `"USB Serial"`（無連字號），比對不到；(2) 比對失敗就 fallback 到 `ports[0].device`，而這台機器上 `/dev/ttyS0`~`/dev/ttyS31`（Linux 內建的虛擬序列埠）排在列表最前面，於是選到錯誤的埠。修正 `find_port()`：關鍵字加入 `"USB SERIAL"`、新增 VID:PID 比對（CH340 1A86:7523、CP210x 10C4:EA60、FTDI 0403:6001），都比對不到時優先選 `ttyUSB*`/`ttyACM*` 而非任意第一個埠。只改了 host 端腳本，沒有動韌體/MCU。驗證：`find_port()` 單獨呼叫回傳 `/dev/ttyUSB0`、`ruff format`/`ruff check` 通過（既有的 `EXE002` shebang 警告為修改前就存在，與此次改動無關）。
- 2026-11-11：`TOF_FILTER_MIN_DISTANCE`/`TOF_FILTER_MAX_DISTANCE`（感測器區域有效性的距離篩選窗）原本是固定值，不會隨平台高度調整。改成 `IRSensorArray::setHeight(heightMm)`：以 `PLATFORM_DEFAULT_HEIGHT_MM`（82.6 mm）量測到的 10~500 mm 為基準，依目前高度與基準高度的差距整段平移（感測器固定在機構上方往下看，使用者實測確認 `height` 數字增加＝平台降低＝感測器到平台距離變遠，兩者視為 1:1 mm 對 mm 的近似）。`main.cpp` 在 `setup()` 與 `h` 指令改高度後都會呼叫 `setHeight()`。驗證：`pio run -e esp32` 通過；只改了距離篩選窗的計算方式，沒有動運動學或 PID。尚未用實體裝置在不同高度下驗證窗口平移後的偵測率。
- 2026-11-11：新增兩個開迴路驗證模式（為後續的「連續彈球」與「球繞圈」閉迴路
  模式鋪路）。架構決定：繞圈的閉迴路版本是「現有 PID + 會動的目標點」而不是新
  控制器，所以水平（目標點軌跡）與垂直（平台高度）拆成兩個正交的軸，不把組合
  塞進 `enum Mode`；開迴路的 `MODE_SWEEP` 不會變成死碼，它之後是永久的診斷工具
  （PID 調壞時用它確認機構與座標系仍正常）。彈球的閉迴路版本會沿用這次替
  `applyTilt()` 加的高度參數，只是把「時間的函式」換成狀態機的輸出。
  - `Config.h` 新增 `SWEEP_TILT_DEG/SWEEP_PERIOD_S/SWEEP_MIN_PERIOD_S` 與
    `HOP_AMPLITUDE_MM/HOP_PERIOD_S/HOP_MIN_PERIOD_S`；`main.cpp` 的 `enum Mode`
    末端加 `MODE_SWEEP`/`MODE_HOP`、`applyTilt()` 加高度參數（預設沿用全域
    `height`，既有呼叫行為不變）、新增 `modeName()`、`rawServoAngle()`、
    `poseWithinServoRange()`、`usableSweepTilt()`、`usableHopAmplitude()`。
  - **發現（既有問題，非這次引入）**：`computeMaxTilt()` 與 `minHeight()/
    maxHeight()` 只看機構可達性，沒有考慮伺服的 `minDeg/maxDeg`。預設高度
    82.6 mm 下 IK 可到 16.3 度，但全方向都不被 `constrain()` 夾限的最大傾角只有
    **12.0 度**；`t 15 0` 這類指令有 201/360 個方向會靜默夾限（最糟超出 9.19
    度）。高度同理：IK 說 60.5~102.3 mm，伺服不夾限的振幅上限只有 ±14.7 mm。
    既有的 `t`/`h` 指令維持原行為沒動，但新的 `w`/`v` 會連續停在極限附近，所以
    改用伺服角度範圍當守衛，被拒絕時會回報目前高度下實際可用的值。
  - 週期下限拆成兩個：`CONTROL_PERIOD_MS`=20 時，掃掠 0.5 秒只有 25 步/圈（每步
    14 度），再短會一格一格跳；振盪是單軸來回，步數可以少一些所以下限 0.2 秒。
  - STAT 欄位完全沒動（`targetX/targetY/height` 本來就在裡面）。`height` 刻意
    維持「基準高度」而非瞬時高度，因為 GUI 的高度 stepper（`heatmap.py`）拿它
    當加減基準，回報振盪值會讓基準抖動；代價是 GUI 看不到振盪波形。
  - `heatmap.py` 同步：`MODE_NAMES` 補兩個名稱、模式顯示的上界從硬寫死的 `3`
    改成 `len(MODE_NAMES)`（之前加模式會漏改而顯示「—」）、新增
    `SWEEP_MIN_PERIOD_S`/`HOP_MIN_PERIOD_S`、`--demo` 模擬器支援 `w`/`v`
    （`w` 會讓球真的繞圈；`v` 只切換模式，因為 demo 的 `_servos()` 不模擬高度）。
  - 驗證：`pio run -e esp32` 成功無警告；host 端用假的 Arduino 標頭編譯真實的
    `PlatformKinematics`，對掃掠/振盪做 108 項檢查全數通過（phi 覆蓋整圈且步進
    連續、被接受的參數全程不夾限、被拒絕的參數確實會夾限）；demo 模擬器互動
    17 項通過；`--demo --snapshot` 版面正常。測試腳本放在暫存目錄，未納入 repo。
  - **尚未實機驗證**：`w`/`v` 都還沒上傳到開發板跑過，第一次請用小傾角/小振幅
    （例如 `w 3 3`、`v 2 1`）確認方向與機構沒問題再加大。
- 2026-11-11（接續）：併入 `11a1d29`（ToF 距離篩選窗依平台高度平移）後調整開迴路
  模式。原本 `IRSensorArray::setHeight()` 只在 `setup()` 與 `h` 指令呼叫，但
  `MODE_HOP` 的平台高度每個控制週期都在變，篩選窗會停在基準高度不動。改成由
  `applyTilt()` 用實際送出的高度呼叫 `setHeight(h)`——它是所有會改變平台高度的
  路徑唯一都會經過的地方，所以離開振盪（`l` / `t` / PID）時也會自動還原；`a`/`d`
  直接角度模式下平台高度無從得知，另外明確還原成基準高度。`h` 指令原本的呼叫
  保留（非 `MODE_TILT` 時不會走 `applyTilt()`，仍然需要）。
  - 記錄一個 `setHeight()` 的既有行為：下緣是 `max(0, TOF_FILTER_MIN_DISTANCE +
    delta)`，而 `TOF_FILTER_MIN_DISTANCE` 只有 10，所以平台低於基準 10mm 以上時
    下緣會被夾在 0、不再跟著走。只是讓下緣更寬鬆（不會濾掉板面），不影響上緣。
  - 驗證：`pio run -e esp32` 成功無警告；新增 53 項篩選窗檢查（振盪期間板面全程
    在窗內、未觸及夾限時餘裕完全不變、跟著走的餘裕不低於不跟著走、離開後還原、
    夾限行為）全數通過；先前的 108 項掃掠/振盪檢查與 demo 互動測試無回歸。
- 2026-11-11（接續）：把散落各處的容許值收進 `Config.h`（全部為等值替換，行為
  不變）。原本硬編在四個地方：`SERVO_CAL_DEFAULT` 裡重複三次的 `40.0f, 140.0f`、
  `a` 指令與 `ServoMotor::setAngle()` 的 `0~180`、`computeMaxTilt()` 的搜尋上限
  `25`／收斂門檻 `0.05`／方向取樣 `10`／安全餘裕 `0.5`、以及開迴路模式的掃描
  步進。新增 `SERVO_RANGE_MIN/MAX_DEG`、`SERVO_HARD_MIN/MAX_DEG`、
  `PLATFORM_MIN/MAX_HEIGHT_MM`、`KINEMATICS_TILT_*`、`SWEEP_PHI_CHECK_STEP_DEG`、
  `RANGE_SCAN_*`（見上方 Architecture）。
  - 伺服角度刻意分成兩組：工作範圍（40~140，運動學與 `d` 指令）與物理極限
    （0~180，只有校正用的 `a` 指令和脈寬換算會用到）。原本兩者都是魔術數字，
    混在一起看不出差別。`ServoMotor` 的脈寬換算同步改成
    `(angle - SERVO_HARD_MIN_DEG) / span`，`SERVO_HARD_MIN_DEG`=0 時與原式等價。
  - 平台高度新增 `minUsableHeight()/maxUsableHeight()`，與運動學取交集。這順帶
    修掉一個 GUI/韌體不一致：`heatmap.py` 寫 61~102，但韌體原本只檢查運動學的
    60.5~102.3，GUI 擋得比韌體嚴。現在兩邊都是 61~102，GUI 的常數也加上對應的
    Config 名稱註解。
  - 驗證：`pio run -e esp32` 成功無警告；新增 32 項等價性檢查（工作範圍與物理
    極限數值未變、脈寬換算在 0/40/90/140/180 度與舊式相同、`computeMaxTilt()`
    仍為 16.3 度、可用傾角仍為 12.0 度、可用振幅仍為 ±14.5mm、常數間的關係如
    工作範圍落在物理極限內）全數通過；既有的 108 + 53 + demo 測試無回歸。
- 2026-11-11（接續）：平台高度下限從 60.5 mm 降到 41 mm。原因是
  `minUsableHeight()` 原本用 `PlatformKinematics::minHeight()`，而那是個**保守的
  解析式估計**，不是求解器的真正極限——它算的是「擺臂完全水平朝外」那一刻的
  高度（`sqrt(l1² - (lb + l2 - lp)²)` = 60.46），但 `solveSpherical()` 在更低的
  高度仍然有解（實測一路到 0 都有解；連桿可及範圍是 17~107 mm，h=0 時轉軸到球
  接頭才 31.25 mm，根本沒超出）。所以把 `PLATFORM_MIN_HEIGHT_MM` 改小沒有用，
  `max()` 會被 60.46 蓋掉。
  - 改成從預設高度往兩邊掃描，找「水平姿態下三顆伺服都不被 `modelToServo()`
    夾限」的範圍，再以 `PLATFORM_MIN/MAX_HEIGHT_MM` 當硬性邊界往內收。目前校正
    值（NVS offset 23/23/27）下實際範圍是 **41.0 ~ 96.9 mm**；純以伺服角度算
    可到約 28 mm，41 是 Config 的硬性下限擋住的。
  - 上限順帶修掉一個舊問題：原本 `h 100` 會被接受，但水平時伺服角度就要 143.8
    度（超出 140），平台連水平都站不住且三腳夾限程度不同會變歪。現在上限
    96.9 mm，`h 100` 會被拒絕。
  - 掃描用整數步數算高度（`PLATFORM_DEFAULT_HEIGHT_MM - i * HEIGHT_SCAN_STEP_MM`）
    而不是反覆加減浮點數，否則累積誤差會讓掃到硬性邊界時回傳 41.000004——顯示
    成 41.0 但輸入 `h 41` 會被拒絕。`h` 指令的比較另外留半個掃描步進的容差。
  - **注意**：高度壓到 60 mm 以下時擺臂會低於轉軸平面（41 mm 時模型角約 65 度，
    預設高度是 88 度），`minHeight()` 原本大概就是想避開這個區域。調低前請先用
    `d` 指令手動確認機構不會干涉。`PLATFORM_MIN_HEIGHT_MM` 就是用來擋這個的。
  - 另：`s` / `h` 回報的「最大傾角」仍是機構值（`MAX_TILT_DEG` 夾過的
    `computeMaxTilt()`），不是伺服實際允許的角度——例如 41 mm 時回報 15 度但
    伺服只到 11 度。`w` 指令用的是嚴格的伺服檢查，`t` 仍用舊的機構判斷。
  - 驗證：`pio run -e esp32` 無警告；新增 15 項高度範圍檢查（範圍內每一點水平
    都不夾限、邊界外確實不可用、顯示值可直接輸入、掃到硬性邊界回傳精確值）；
    既有 108 + 53 + 32 項全部重新編譯後無回歸；實機確認 `h 30`/`h 100` 被拒、
    `h 41`/`h 96.9`/`h 60` 被接受。
- 2026-11-11（更正）：**撤回前一則「平台高度下限可以降到 41 mm」的結論，那是
  錯的**，而且當時已經上傳到開發板。兩個錯誤：
  - **高度方向說反了**：`h` 是平台中心離基座的高度，`maxHeight()` 是連桿完全
    伸直（`l1+l2`=107）＝平台**最高**，所以 **h 越大＝平台越高**。先前寫成
    「數字越大＝平台越低」是照抄 merge 進來的 `11a1d29` 註解而沒有驗證。那段
    註解的推理（「感測器裝在上方往下看」＋「高度增加＝平台降低」）兩處都不對，
    不過 `setHeight()` 的公式（+delta）剛好仍然正確——感測器在壓克力板**下方**，
    平台升高＝離感測器更遠。
  - **`minHeight()` 不是保守估計，是機構奇異點**：模型角在 h≈60.46 達到極大值
    （89.9 度，擺臂轉到水平），再低就折回另一個解分支。實測同一個模型角對應兩
    個高度：64.63 度 →{80.6, 42}、76.20 度 →{71.5, 50}。我們只能控制伺服角度，
    所以從預設高度下 `h 41` 送出的角度同時也是 h≈80.6 的角度，平台會停在上分支
    的 80.6 mm，**根本到不了 41**。低於奇異點的高度需要讓擺臂穿過水平姿態翻到
    另一分支，不是下指令能做到的。
  - 修正：新增 `heightFloor()` = max(奇異點, `PLATFORM_MIN_HEIGHT_MM`)，
    `minUsableHeight()` 從它開始掃描。可用範圍回到 **60.5 ~ 96.9 mm**（上限仍是
    上一輪修好的伺服限制，`h 100` 會被拒絕）。
  - 依需求把 minHeight 參數化：`Config.h` 新增
    `PLATFORM_KINEMATIC_MIN_HEIGHT_MM`，設 0（預設）表示自動用
    `PlatformKinematics::minHeight()` 算，只有在實際機構與 Config 的尺寸不符、
    量測出不同的奇異點位置時才填實測值覆寫。`PLATFORM_MIN_HEIGHT_MM` 維持原本
    「再往內收的硬性邊界」語意，不會讓範圍超出奇異點。
  - `heatmap.py` 的 `HEIGHT_MIN_MM` 同步改為 60.5（原本跟著改成 41）。
  - 驗證（全部在 host 端，未動馬達、未上傳）：`pio run -e esp32` 無警告；新增
    15 項檢查（maxHeight 即連桿伸直、模型角極大值落在 minHeight、奇異點以下的
    高度全都在上分支有同角度對應點 9/9、修正後下限不低於奇異點、可用範圍內模型
    角對高度嚴格單調＝未跨越奇異點、41 mm 已被拒絕）；既有 108 + 53 + 32 項
    重新編譯後無回歸。
  - **開發板上目前仍是錯誤版本（下限 41）**，重新上傳前請勿用 `h` 設低於 60.5
    的值——那會讓平台跑到上分支的另一個高度，而不是你以為的低位置。
- 2026-11-11（接續）：依需求把高度與伺服角度的上下限收斂成 **Config.h 單一來源，
  其他模組一律尊重**。起因是使用者把下限改成 50 卻「還是卡在 60.5」——實際擋住
  的是 `heatmap.py` 自己抄的 `HEIGHT_MIN_MM`，同一個限制散在 Config.h、main.cpp
  的推導邏輯、GUI 常數三個地方。
  - **高度**：`PLATFORM_MIN/MAX_HEIGHT_MM` 成為唯一來源，`minUsableHeight()/
    maxUsableHeight()` 直接回傳它們，不再被運動學或伺服掃描覆寫（移除
    `heightFloor()`、`PLATFORM_KINEMATIC_MIN_HEIGHT_MM` 與掃描邏輯）。目前設定
    50.0 ~ 96.9 mm。
  - 改以**開機警告**取代阻擋：`warnHeightRange()` 在設定低於機構奇異點、或上下
    限的水平姿態超出伺服角度時印警告但不阻擋——無法自動判斷 Config 的機構尺寸
    是否與實體相符，所以由使用者決定。實機確認警告會印出。
  - **伺服安全角度**：新增 `SERVO_SAFE_MIN/MAX_DEG`，由
    `ServoMotor::setAngle()` 夾限，是所有模組（含 `a`/`d` 指令與未來新增的模式）
    的最後防線。角度設定現在分三層：`SERVO_HARD_*`（物理量程，只用於脈寬刻度）
    ⊇ `SERVO_SAFE_*`（安全角度）⊇ `SERVO_RANGE_*`（運動學工作範圍）。
  - **GUI 不再抄設定**：STAT 末端新增 `hMin,hMax,servoMin,servoMax` 四欄
    （23 → 27 欄），`heatmap.py` 的 `App.limit()` 一律以 STAT 為準，原本的常數
    降級成「尚未連線時的後備值」。改 Config.h 後 GUI 自動跟著變，不需要改
    Python。新增一項 Config.h↔GUI 後備值的一致性檢查（解析兩個檔案比對）。
  - 驗證：`pio run -e esp32` 無警告；新增 20 項（Config 為唯一來源、安全角度對
    9 種輸入都夾進範圍、三層角度關係、設定範圍內無姿態被夾限）＋ GUI 11 項
    （27 欄、`limit()` 的 STAT/後備值切換、韌體改設定時 GUI 跟著變）＋ 一致性
    4 項；既有 108 + 53 + 32 項無回歸。已上傳，實機確認 `h 50`/`h 55`/`h 96.9`
    接受、`h 49`/`h 97` 拒絕、STAT 27 欄且四個限制值正確、開機警告正常。
  - **保留的已知事實**：`h 50` 雖然被接受，但 50 mm 在奇異點以下，平台實際會停
    在上分支的對應高度（模型角 76.2 度 ↔ 71.5 mm），不是 50 mm。要真的降低平台
    必須改機構尺寸（`Config.h` 的 lp/l1/l2/lb），例如連桿 l1 從 62 縮到 51.9 可
    讓奇異點降到 50 mm，代價是最高高度從 102.3 降到 91.7。
- 2026-11-11（更正 2）：**「60.5 mm 是機構奇異點」也是錯的**，使用者實測指出機構
  在該點沒有折返（搖桿與推桿並未共線），反轉的是伺服角度。查 `solveVector()`
  後確認這是**程式的分支選擇問題**：
  - `PlatformKinematics.cpp` 原本寫 `double c13 = sqrt(z1), c23 = sqrt(z2),
    c33 = sqrt(z3);`——`c?3` 是擺臂末端關節的 Z 座標，一律取正根，等於強制擺臂
    末端不得低於基座平面。`th = atan2(..., c13)` 因此被限制，模型角上限正好是
    90 度（擺臂水平，Z=0）。
  - 低於該高度時求解器不是沿著負的 Z 延伸，而是跳到鏡像解，所以模型角由升轉
    降、伺服角反向。**擺臂水平（Z=0）在機構上沒有任何特殊性，不是力學死點**
    （死點是擺臂與連桿共線），先前說「機構奇異點」「過中心機構會卡死」都不對。
  - 修正：`solveVector()/solveSpherical()/computeMaxTilt()` 新增
    `armBelowBase` 參數（預設 false，行為完全不變），為 true 時 `c?3` 取負根，
    模型角可超過 90 度。`Config.h` 新增 `ALLOW_ARM_BELOW_BASE`（預設 false），
    `main.cpp` 的 `armBelowBaseFor(h)` 在開關開啟且高度低於交界時套用。
  - 實測延伸結果（host 計算，含開發板的 NVS offset 23/23/27）：模型角在
    40~62 mm 之間隨高度下降嚴格遞增（88.04 → 118.45），跨越交界處無跳變；
    伺服角 86.9 → 56.5 度，**全程在安全範圍 40~140 內，不需要重新安裝舵機**。
  - `PLATFORM_MIN_HEIGHT_MM` 暫設 62.0（交界 60.46 再留約 2 度餘裕），開關關閉
    時的安全值。開啟 `ALLOW_ARM_BELOW_BASE` 後可往下放寬到約 40。
  - **開啟前必須確認擺臂往下擺不會撞到底板或結構件**，可用 `d` 指令手動轉到對應
    的伺服角度（例如 40 mm 對應腳 1 約 56.5 度）檢查。
  - 驗證（全部 host 端，未動馬達、未上傳）：`pio run -e esp32` 無警告；新增 11
    項（預設關閉時模型角/computeMaxTilt 完全不變、負根＝對 90 度鏡射、負根在
    40~交界之間嚴格遞增、跨交界整體單調且無跳變、伺服角全在安全範圍、對照組
    確認不切負根會反轉）；既有 108 + 53 + 32 + 22 項無回歸。
- 2026-11-11（工具）：設定 mypy。mypy 2.4.0 裝在使用者的 `~/.local/bin`（不在
  `script/requirements.txt`），編輯器的擴充套件一直以預設值在這個 repo 執行
  （`.mypy_cache/` 為證），但 repo 內沒有任何設定檔。實際只有 3 條錯誤，全是
  pyserial 缺型別 stub，程式本身乾淨。新增 `mypy.ini`（`files = script`、
  `[mypy-serial.*] ignore_missing_imports`），並把漏掉的 `.mypy_cache` 加進
  `.gitignore`（`.ruff_cache` 本來就有）。驗證：從 repo 根、`script/`、指定檔案
  路徑三種 cwd 執行皆為 `Success: no issues found`；`ruff` 不受影響。
- 2026-11-11（高度上下限的成因）：釐清「為什麼高度調不上去/調不下去」。
  - **上限有三層**（見上方 Architecture）。使用者回報「大於 100 會說無法平衡」
    即第二層：`computeMaxTilt()` 在 101.67 mm 歸零，`h` 指令的
    `if (newMax <= 0)` 就印「這個高度無法保持水平」。真正的機構極限是
    102.33 mm（連桿 62 + 擺臂 45 = 107 完全伸直，水平跨距固定 31.25）。
  - **下限由伺服安全角度決定**。把 `SERVO_SAFE_*`/`SERVO_RANGE_*` 從 40~140
    放寬到 20~160 後，可用高度變成 20.1 ~ 102.2 mm；`h 20` 只差 0.1 mm 會被夾限
    （模型角 154.99 度對應伺服 19.9 度，低於安全下限 20）。放寬前的下限是
    30.3 mm。
  - `PLATFORM_MIN/MAX_HEIGHT_MM` 目前為 20 / 100，`Config.h` 的註解已改成記錄這
    三層的實際數字（原註解還停在 50 / 96.9 的舊值）。
- 2026-11-18：實作閉迴路球繞圈（`q` 指令），接續 2026-11-11 那則「繞圈的閉迴路
  版本是現有 PID + 會動的目標點」的架構決定。新增 `MODE_ORBIT`（附加在
  `enum Mode` 最後），只在 `loop()` 最後 PID 那一段多算一個會隨時間繞著
  `(targetX, targetY)` 轉的瞬時目標點（`targetX += radius*cos(ang)` 等），餵給
  跟 `MODE_BALL` 完全同一份 `BalanceController::update()`，不是新控制器；圓心
  不會被 `q` 改寫，維持跟 `MODE_HOP` 一樣「基準值穩定、瞬時值只在算 PID 時用」
  的設計。`Config.h` 新增 `ORBIT_RADIUS_MM/PERIOD_S/MIN_PERIOD_S/MAX_RADIUS_MM`
  （皆為保守起始猜測，無機構限制）；`q` 指令需 `USE_IR_SENSOR`（手動模式沒有
  連續球位置回饋，繞圈沒有意義）。
  - 讀過 `BalanceController.cpp` 確認微分項取的是球的「量測值」變化
    （`lastX/lastY`），不是目標點的變化，所以移動目標點不會造成微分項暴衝；
    控制週期沒變，延遲只來自既有的 `CONTROL_PERIOD_MS`，沒有引入新的大延遲
    ——這是選這個實作方式（沿用 PID）而不是另外寫一個軌跡追蹤控制器的理由。
  - `modeName()`/`printStatus()`/`printHelp()` 補上 `MODE_ORBIT`；
    `script/heatmap.py` 的 `MODE_NAMES` 補「球繞圈」、`DemoLink` 新增 `q` 指令
    解析與 `mode == 5` 的物理模擬（沿用 `mode == 0` 的 PID 邏輯，目標點改成繞
    `(tx, ty)` 轉動），新增 `ORBIT_MIN_PERIOD_S`/`ORBIT_MAX_RADIUS_MM` 常數。
  - 驗證：`pio run -e esp32` 成功無警告；`ruff format`/`ruff check`/`mypy`
    通過；另外直接匯入 `heatmap.DemoLink`（不碰 pygame 顯示，因為這台機器沒有
    X/Xvfb 跑不了 OpenGL 視窗）寫了一份獨立腳本驗證：繞圈目標點到圓心距離恆為
    半徑、四個時間點位置互不相同（真的在繞）、半徑超過上限或週期低於下限會被
    拒絕、合法參數會進入 `mode == 5`。測試腳本放在暫存目錄，未納入 repo。
  - **尚未實機驗證**：這是全新的閉迴路模式，半徑/週期的預設與上下限都只是起
    始猜測；第一次上傳請先用小半徑、長週期（例如 `q 10 3`）確認球真的會沿著
    PID 給的軌跡繞圈、再加大。
- 2026-11-18（接續）：`script/heatmap.py` 的「韌體訊息」卡片原本只顯示最新幾
  行、不能捲動，`?` 指令印出的完整指令說明一次性塞爆就看不到前面幾行。改為可
  捲動：`Telemetry.snapshot()` 的 `log` 欄位不再只回傳最後 40 行，改回傳
  `self.log` 全部（最多 `deque(maxlen=200)` 的 200 筆），`App` 新增
  `log_scroll`（從最新訊息往上捲動的行數，0 = 貼底顯示最新）與 `log_drag`
  （拉桿是否正在被拖曳）兩個狀態，`center()` 裡算出目前可視窗口
  `log[start:end]`；捲動方式兩種：滑鼠移到卡片上用滾輪（每格 3 行），或拖曳
  卡片右側新增的拉桿（軌道高度比例對應可視行數/總行數，點擊軌道任意位置也會
  直接跳到對應捲動位置）。訊息不足一屏（`max_scroll == 0`）時不畫拉桿、
  `log_scroll` 強制清零，行為跟改之前一樣。
  - 驗證：`ruff format`/`ruff check`/`mypy` 通過；這台機器沒有 X/Xvfb 跑不了
    OpenGL 視窗，所以另外寫了一份獨立腳本，把 `rows`/`max_scroll`/捲動後的
    `start,end`/拉桿位置換算這幾段數學邏輯抽出來跑，確認：可視行數算對、滾輪
    往上捲會看到較舊的行、捲過頭會被夾在 `max_scroll`（不會變成負索引）、
    `log_scroll` 越大（看越舊的訊息）拉桿位置越靠上、訊息不足一屏時全部顯示
    不裁切。測試腳本放在暫存目錄，未納入 repo。**GUI 本身尚未實際操作驗證**
    （沒有可用的顯示環境跑 pygame/OpenGL），上傳後請實際試一下滾輪與拖曳拉桿。
- 2026-11-18（接續）：韌體訊息卡片的高度改成動態，不再固定 112px。原本熱圖
  受「寬度」限制而縮小時（視窗偏高），色階（lo/hi 色階條與標籤）下方常留有
  一大段閒置空間、卡片卻只有固定的小高度；現在卡片的頂端改成緊接在色階正
  下方，一路往下填到視窗底部，閒置空間都讓給它顯示更多行。熱圖受「高度」
  限制長滿時（視窗偏矮）則退回原本 112px 附近的保底值，不會壓到熱圖——計算
  熱圖可用高度的 `y1` 本來就用這個保底值幫卡片留空間，所以不會反過來被卡片
  擠到。
  - 驗證：`ruff format`/`ruff check`/`mypy` 通過。沒有顯示環境跑不了
    pygame，另外把版面公式（`side`/`log_top`/`log_h`）抽出來跑三種視窗比例
    （偏高、接近設計尺寸、偏矮），確認：偏高時卡片明顯長高（吃掉閒置空間）、
    設計尺寸附近跟改之前的 112px 差不多（沒有突兀的跳變）、偏矮時退回保底值
    且沒有壓到熱圖。測試腳本放在暫存目錄，未納入 repo。**GUI 尚未實際操作
    驗證**，上傳後請用不同視窗長寬比例確認版面跟手感符合預期。
- 2026-11-26：`q`（閉迴路球繞圈）指令的瞬時目標點在熱圖上畫出來，方便比對
  球的實際位置跟指令希望它在哪。只改 `script/heatmap.py`，韌體沒動。
  - 瞬時繞圈目標點只存在於 `main.cpp` 的 `loop()` 區域變數，不在 STAT 裡
    （STAT 的 `tx/ty` 是圓心，不是會動的點），所以 GUI 自己依公式重算：新增
    `App.note_orbit_cmd()`，在指令輸入框送出 `q 半徑 週期` 的那一刻（Enter
    鍵的 handler）記下半徑/週期與 `time.time()`，跟韌體在指令被接受那一刻設
    `orbitStartMs = millis()` 的時間點近似對齊；熱圖畫圖時若目前 STAT 的
    `mode` 是球繞圈（5）就用同一個公式（`2π·t/period` 轉成繞圈偏移量）重算，
    否則（PID 自動平衡模式，mode=0）直接畫靜態目標點 `tx/ty`。只能從指令輸入
    框打 `q` 才會被記錄到；GUI 目前沒有專門的繞圈按鈕。
  - 新增 `platform_mm_to_grid()`：`sensorToPlatform()`（旋轉/翻轉）與
    `BallPositionEstimator::gridToMm()`（`tan(視角)×距離`）的反運算，把目標點
    的平台座標 mm 換算回感測器格點座標畫在熱圖上；用目前量到的距離
    （STAT 的 `dist`）當近似深度，跟估測器本身的近似程度一致。新增
    `TOF_FOV_DEG`（需與 Config.h 一致，先前 GUI 沒有這個常數）。熱圖上畫一個
    十字（ACCENT 色，跟球的圓圈/傾斜箭頭區分），落在視野外或距離無效
    （`dist<=0`）時不畫。
  - 驗證：`ruff format`/`ruff check`/`mypy` 通過；獨立腳本測試
    `platform_mm_to_grid()` 對多組格點座標跟 `gridToMm`/`sensorToPlatform` 的
    正向公式往返一致（誤差 < 1e-3 格）、距離無效回傳 `None`；
    `note_orbit_cmd()` 對合法 `q`、超出範圍的 `q`、不相關指令（如 `g`）分別
    驗證半徑/週期/時間有沒有被更新；重算瞬時目標點的完整邏輯（含時間偏移）
    跑過一次確認落在視野內、不拋例外。測試腳本放在暫存目錄，未納入 repo。
    **GUI 尚未實際操作驗證**（沒有顯示環境跑 pygame/OpenGL），上傳後請實際
    下 `q` 指令確認十字會跟著轉、停在合理位置。
- 2026-12-03：修正 `BalanceController` 微分項的 dt 來源。起因是觀察到控制迴圈
  （`CONTROL_PERIOD_MS`=20ms，50Hz）跟 IR 感測器更新頻率（4x4 為 60Hz，約
  16.7ms/幀）是兩條互不同步的時脈，但微分項 `(x - lastX) / dt` 原本一律用控制
  tick 的間隔當 dt，而 x 實際上是依感測器幀的節奏在變。
  - 推導：60Hz 跟 50Hz 的差頻是 10Hz，每 100ms 的週期裡，6 個感測器幀要分配
    給 5 個控制 tick，所以每 5 個 tick 會有一次「這一拍用的幀其實跳過了中間
    一幀」，該拍兩個連續被使用的幀之間的真實時間差變成 33.3ms（平時是
    16.7ms），但微分仍除以固定的 20ms（控制 tick 間隔）——平時低估約 17%，
    那一拍則高估約 67%，形成跟差頻同週期（10Hz）的微分震盪。
  - 修正：`BalanceController::update()` 新增 `newSample`/`measDt` 兩個參數，
    把微分的 dt（必須是感測器真實幀間隔）跟積分的 dt（維持控制週期即可，
    zero-order hold 誤差可忽略）拆開；`newSample` 為 false（這個控制 tick
    沒有拿到新一幀）時直接保留上次的微分值，不重算、也不讓它衰減。
    `main.cpp` 新增全域 `ballFrameMs`（`irBall.x/y` 最近一次被新幀更新的
    時間戳，在感測器區塊的 `est.valid` 分支設定）與控制 tick 內的
    `newBallSample`/`measDt` 計算（比較 `ballFrameMs` 跟上次控制 tick 用的
    幀時間戳）。`MODE_BALL`/`MODE_ORBIT`（修正模式 0）的 `pid.update()` 呼叫
    改用這兩個新參數；`MODE_BOUNCE` 的呼叫為了不影響既有行為，固定傳
    `newSample=true, measDt=pidDt`（跟修正前用同一個 `pidDt` 當 dt 的行為
    完全等價，沒有套用新邏輯）。
  - **未處理**：`MODE_ORBIT` 回授模式 1/2（`orbitRadialOut` 的 `vx/vy`
    微分，用 `dtc = constrain(dt, ...)`）有一樣的時脈不同步問題，但不是這次
    使用者問的範圍，之後需要時再套用同樣的 `newSample`/`measDt` 模式。
  - Host mock 測試（36 項，測試腳本放暫存目錄未納入 repo）：技巧是把
    `kp=0, ki=0, kd=1, outputAlpha=1` 塞進真正的 `BalanceController`，這樣
    `toSpherical()` 算出的 `thetaDeg` 直接等於微分項 `|dX|` 本身，可以黑箱
    驗證函式庫本體（不用動私有成員）。用這個技巧模擬等速移動的球（60Hz
    感測器 vs 50Hz 控制），比對「修正前公式」（固定用控制 tick dt）跟修正後
    的函式庫：修正前最差誤差 66.7%（跟上面推導的 beat ripple 量級吻合），
    修正後最差誤差只剩 0.0002%（浮點數誤差量級）；另外測了感測器比控制迴圈
    慢（newSample 會真的出現 false）的情境，確認微分值會保持不變、不會變成
    NaN；球消失/重新出現、積分項 reset 等既有行為也沒有回歸。
  - `pio run -e esp32` 編譯成功；`clang-format -i -style=file` 排版過
    `BalanceController.h/.cpp` 與 `main.cpp`。
  - 實機驗證（COM: `/dev/ttyUSB0`，已上傳正式版）：開機訊息與 STAT 正常；
    送 `r` 開自動平衡跑約 6 秒，54 筆 STAT 顯示 `present` 在 0/1 間正常切換
    （球有被偵測到也有短暫跑出視野）、`theta`/`phi`/球位置皆為有限值、三顆
    伺服角度全程在安全範圍內，沒有卡死或 NaN；結束後送 `l` 確認回到水平
    （`theta=0.00`）。**STAT 的輸出週期剛好是 100ms，跟這次修的差頻
    （10Hz=100ms）同量級，單靠 STAT 數值不容易直接看出震盪有沒有改善**，
    這次對「震盪變小」的信心主要來自 mock 測試的數學驗證，實際球在盤面上
    滾動是否更平滑，需要使用者肉眼確認。
- 2026-12-03（接續）：實機診斷球在平台邊緣被強度濾掉的問題。先在
  `BallPositionEstimator`/`main.cpp` 加暫時的 `BallDiag` 輸出（每一幀的
  `base`/`thr`/`bestSize`/`maxLogS` 及其位置，經 `DATA` 同一個節流輸出成
  `DIAG,...` 序列埠行），上傳後分兩段量測，量完都已還原成正式版、重新上傳。
  - **第一段（誤以為沒放球，其實球一直在）**：4x4、30 秒、522 筆、自動平衡
    中球被推動（theta 0~20 度）。一開始誤判「球還沒放」的那段其實球已經在
    中心，之後更正。
  - **第二段（確認真的沒有球）**：手動 `t` 指令掃過 9 組 (theta, phi)
    （0~20 度 x 4 個方向），230 筆，確定空板。關鍵發現：
    - **空板本身偶爾會被誤判成球**：230 筆裡有 1 筆（theta=10°, phi=270°）
      `bestSize=2` 且通過 `MIN_ZONES_4X4=2`，被 `estimate()` 判定為有效球
      （`gx=1.51, gy=1.0`）。在目前設定下，誤判率不是 0，只是很低
      （約 0.4%）。
    - **空板鏡面殘留的強度跟真球幾乎完全重疊**：空板在 theta=0（水平）時
      `maxLogS` 平均 2.603、最高到 **3.453**；而有球時球本身的強度範圍是
      2.86~3.52。兩者高度重疊，**不可能只靠強度門檻（`MIN_PEAK`/`RISE`）
      分辨鏡面殘留跟真球**——調低門檻不會讓「邊緣的真球」更容易被接受，
      只會讓「空板的鏡面殘留」更容易被誤判成球，兩者會同時變多。
    - 鏡面殘留熱點的位置集中在視野中心附近（(1,1)/(2,1)/(2,2) 最多），但
      邊角 (0,0)/(2,3)/(3,0) 也出現過，不是乾淨地只出現在中心，無法單純
      用「離中心多遠」當判斷依據。
    - 空板的 `maxLogS` 隨傾角有下降的趨勢（theta=0 平均 2.603，
      theta=10/20 平均多半降到 1.6~2.8，依方向不同），但即使傾斜，偶爾還
      是會衝到 2.9~3.1。
  - 第一段資料另外釐清：之前（上一則記錄）以為「`bestSize=1` 被拒絕的 53
    筆主要卡在 `MIN_ZONES`、只有 4 筆真的卡在 `MIN_PEAK`」的結論不變，但
    那 4 筆原本被誤判讀成「空板雜訊」，其實是真球訊號的雜訊低谷（球一直都
    在），所以 `MIN_PEAK` 偶爾擋下**真球**的情況也是存在的，只是次數很少
    （4/522）且沒有觀察到跟傾角相關。
  - **修正結論**：調 `MIN_PEAK`/`RISE`（甚至 `MIN_ZONES`）都不是安全的路
    ——空板本身已經會不穩定地衝到接近真球的強度，調鬆任何一個門檻都會讓
    這個既有的低機率誤判變得更頻繁，而不會解決「邊緣容易只點亮 1 格」的
    根本問題。真正該修的方向，是**不依賴單幀強度**的機制：
    1. **漏幀容忍（coasting）**：目前 `irBall.present = est.valid` 每一幀
       直接反映這一幀的結果，一旦某一幀因為 `MIN_ZONES` 被拒絕
       （就算只是暫時的、下一幀馬上又偵測到），`BalanceController::update()`
       會立刻當作「球不在」，重置積分、`hasLast=false`、微分歸零，下一次
       重新偵測到時微分又要從 0 開始建立。以第一段資料估計，自動平衡期間
       大約 6~11% 的幀會這樣被重置一次，很可能是球在邊緣時感覺到「跳動」
       的主要來源之一（不是量化本身，是每次漏偵測都讓 PID 的微分/積分狀態
       重開一次）。可以改成：連續漏偵測在容忍幀數以內（例如 2~3 幀）時，
       維持上一個已知位置，不當作「球不在」，超過才真的衰減。這個做法不
       改動任何偵測門檻，風險最低。
    2. **次格點內插**：`BallPositionEstimator.cpp` 第 136~149 行的重心只對
       `label==bestId`（過門檻且連通）的格子加權，`bestSize=1` 時重心必然
       等於整數座標（見下方與使用者的討論）。可以改成以背景為基準
       （`w = max(0, s-base)`）、把區塊外圍一圈鄰居也納入加權，即使只有
       1 格過門檻也能靠鄰居的次門檻訊號內插出次格點位置，跟下面的漏幀
       容忍是互補的兩個修法。
    3. **軌跡連續性放寬 `MIN_ZONES`**：只有在「最近幾幀都穩定追蹤到球、且
       這一幀的候選剛好在附近」時才放寬成 1 格也算數；沒有穩定追蹤紀錄時
       （例如球剛进入視野、或空板偶發的孤立亮點）維持原本的 `MIN_ZONES`。
       工程量比前兩個大，等前兩個做了之後視情況再評估要不要做。
  - 以上三個方向都還沒實作，待使用者確認要先做哪個。測試腳本與記錄檔放在
    暫存目錄，未納入 repo。
- 2026-12-03（接續）：實作上面三個方向的第 1 個——漏幀容忍（coasting）。
  - `Config.h` 新增 `BALL_MISS_TOLERANCE_FRAMES`（預設 3，為保守起始猜測）。
    `main.cpp` 把 `irBall.present = est.valid;` 這行拿掉，改成三段式：
    `est.valid` 時正常更新（含兩層濾波）並把 `present` 設 true；
    `!est.valid` 但「上次有穩定追蹤到球（`ballFHasLast`）且連續漏判次數還
    在容忍範圍內」時，維持上一個已知位置與 `present=true`，但**不更新**
    `ballFrameMs`（讓下個控制 tick 的 `newBallSample` 自然是 false，微分
    維持上次值，銜接 2026-12-03 稍早那次 `BalanceController` 的 dt 修正，
    不會把「暫時沒有新幀」誤判成「球沒動」而把微分拉成 0）；超過容忍次數
    才真的判定球消失，重置兩層濾波狀態與 `ballMissStreak`，讓球之後真的
    重新出現時視為全新偵測（不經平滑，避免把消失期間的位移當瞬間移動）。
    `ballMissStreak` 在每次 `est.valid` 時歸零，不會跨越不連續的漏判區間
    累積。
  - Host mock 測試（39 項，逐行對照 `main.cpp` 實際程式碼謄寫成獨立函式，
    測完有再比對一次原始碼確認一致；測試腳本放暫存目錄未納入 repo）：
    涵蓋穩定偵測、容忍範圍內單幀/多幀漏判仍維持 `present=true` 且位置不變、
    剛好等於容忍上限仍成立、超過容忍上限才真的判定消失且濾波狀態重置、
    冷啟動（從沒偵測過）不會誤觸發容忍、漏幀計數不會跨不連續區間累積，
    全數通過。
  - `pio run -e esp32` 編譯成功；`clang-format -i -style=file` 排版過
    `main.cpp`/`Config.h`。
  - 實機驗證（`/dev/ttyUSB0`，球實際放在板上）：上傳後開自動平衡跑 25 秒，
    218 筆 STAT（100ms 一筆）**`present` 全部是 1**（修正前的測試裡，54 筆
    STAT 中有數筆是 0），球位置、傾角、伺服角度都在正常範圍，無 NaN、無
    暴衝。但 STAT 本身是 100ms 節流後的快照，不是逐感測器幀的紀錄，沒辦法
    從這個粒度直接驗證「容忍範圍內的漏判」真的變少或變成 0——這次能確認的
    是「至少在 100ms 的取樣粒度下，球沒有再被判定成消失過」，更細的逐幀
    行為以 mock 測試的驗證為準。
  - 上傳診斷版（`BallDiag`）量測空板基準時，拔掉韌體後曾一度讀不到序列埠
    資料（`pio run -t upload` 的 esptool 重置流程結束後，RTS/DTR 的狀態
    有時會讓 ESP32 卡在重置狀態，開 pyserial 直接讀取會拿到 0 bytes）；
    手動對 RTS 腳位做一次低→高→低的脈衝就能讓它重新開機，單純是序列埠
    重置的時序問題，跟這次改的程式邏輯無關。
  - **尚未做（視這次效果夠不夠再評估）**：次格點內插（重心只對過門檻格子
    加權，`bestSize=1` 時位置仍是整數格）、軌跡連續性放寬 `MIN_ZONES`。
- 2026-12-03（接續）：實作第 2 個方向——次格點內插。`Config.h` 新增
  `BALL_CENTROID_SOFT_MARGIN_LOG10`（0.3，固定值、不跟著 `RISE` 走，理由
  見該常數的註解）。`BallPositionEstimator.cpp` 的位置重心改成：區塊本身
  （`label==bestId`）加外圍一圈鄰居，權重 `w = max(0, s - (thr - margin))`
  （只讓「接近門檻」的鄰居貢獻權重，不是整個背景都算進來）；距離估計維持
  只用區塊本身的格子，跟位置分開算。
  - **重要但容易忽略的限制**：這個改動完全沒有碰 `MIN_ZONES` 的判斷式
    （`if (bestId < 0 || bestSize < minZones) return out;` 還在第 5 步
    之前），所以 `bestSize==1` 的幀照樣會在這裡被判定無效、直接
    return，根本不會跑到次格點內插的程式碼。**單獨這個改動不會讓任何一幀
    「原本會被濾掉的邊緣球」變成有效**，只對「本來就有效（`bestSize>=2`）
    的偵測」的座標精度有幫助。要讓這次改的次格點內插真的對「邊緣被濾掉」
    這個問題起作用，必須搭配第 3 個方向（軌跡連續性放寬 `MIN_ZONES`，讓
    `bestSize==1` 在特定條件下也能進到這裡）才有意義；目前只做了這一步，
    還沒做那一步。
  - Host mock 測試（11 項，合成「球 + 每格獨立隨機背景 + 高斯漫射＋雜訊」
    的網格，`BALL_SPIKE_JUMP`/`RISE`/`MIN_PEAK`/`MIN_ZONES` 等參數沿用
    `Config.h` 的真實常數；OLD 版是修改前公式的逐行複製，NEW 直接呼叫
    修改後的真正函式庫；測試腳本放暫存目錄未納入 repo）：
    - **偵測判斷完全不受影響**：2000 筆隨機合成網格，新舊公式對「有沒有
      偵測到球」的判斷 0 筆不一致（驗證上面那個限制：這次只改座標精度，
      不改偵測門檻）。
    - **`bestSize>=2` 時座標明顯更準**：5 種雜訊程度下，平均誤差從舊公式
      的 0.146~0.174 格降到新公式的 0.059~0.106 格（降了約 40~60%），
      包含球位置剛好落在 4 格共用的格點、3 格或 2 格相連等各種情況。
    - **高雜訊下沒有暴衝**：同一組位置分別在低雜訊(0.02)跟高雜訊(0.3)、
      新舊公式都仍判定有效的配對樣本（1454 組）下比較，高雜訊時新公式的
      絕對誤差（0.166 格）仍然小於舊公式（0.198 格）；但誤差「相對自己
      低雜訊基準」的成長倍數（1.97x）確實比舊公式（1.32x）大一些——這是
      因為新公式的基準誤差本來就小很多，同樣的絕對雜訊變動佔比看起來更
      明顯，不是新公式真的更不穩定（絕對誤差全程都比舊公式低）。
    - **遠處的獨立雜訊熱點不會拉走位置**：球在角落、對角角落另外灌一個
      遠高於門檻但不相連的強雜訊點（模擬鏡面殘留），估測位置誤差 0.000
      格——軟性加權只在偵測到的區塊外圍一圈，不會被不相連的熱點影響，
      對應使用者原本擔心「內插會不會把雜訊也算進去」的疑慮。
  - `pio run -e esp32` 編譯成功；`clang-format -i -style=file` 排版過
    `BallPositionEstimator.cpp`/`Config.h`。實機驗證（`/dev/ttyUSB0`，球在
    板上）：上傳後自動平衡跑 20 秒，174 筆 STAT 中 173 筆 `present=1`
    （99.4%），傾角 0.21~19.96 度、伺服角度皆在安全範圍、無 NaN，沒有
    觀察到回歸；因為這個改動不影響 `MIN_ZONES` 的判斷，预期實機的
    `present` 比例跟上一版（漏幀容忍）相近，這次測得的結果也確實如此。
- 2026-12-03（接續）：實作第 3 個方向——軌跡連續性放寬 `MIN_ZONES`。先確認
  「拉高平台高度解決邊緣掉幀」不是乾淨的路（使用者實測：球離感測器更遠，
  即使重調強度參數也更容易誤判，推測是距離變遠時單一格子的物理涵蓋範圍
  變大，球可能只佔格子視角的一部分、該格讀到的是「球+背景」混合的平均值，
  稀釋了波峰對比，不是單純整體訊號衰減、調門檻補不回來的），所以維持原本
  高度、回到軟體面。
  - `BallPositionEstimator`：`BallEstimate` 新增 `bestSize` 欄位（不是
    `BallDiag` 那種測完就還原的診斷用欄位，這次是正式留下來的功能）；
    `estimate()` 不再是「`bestSize < MIN_ZONES` 就直接 return 空的
    `BallEstimate`」，改成只要 `bestId>=0`（有任何過門檻的連通區塊，不論
    大小）就照常算出候選位置（用同一套次格點內插）跟 `bestSize`，最後才
    套用 `out.valid = bestSize >= minZones` 這個嚴格判斷——估測器本身仍然
    維持無狀態、不知道追蹤歷史，只是把「候選在哪」跟「夠不夠格當正式偵測」
    分開回報，決定權交給呼叫端。
  - `Config.h` 新增 `BALL_TRACK_CONTINUITY_RADIUS_MM`（20mm，暫沿用
    `BALL_MAX_JUMP_MM` 的量級）。`main.cpp` 在 `est.valid` 之外新增
    `effectiveValid`：`est.valid` 為 false 但「最近有穩定追蹤到球
    （`ballFHasLast`）且候選區塊 `bestSize>=1`、候選位置離上次已知位置在
    這個半徑內」時，也當作真的偵測到，用候選位置走正常的兩層濾波（跳動
    拒絕＋指數平滑），不是只是單純 coasting 維持舊值。這樣鏡面殘留（固定
    在視野中心附近、不會跟著一個正在被追蹤、持續移動的球）正常情況下進不
    了這個窗口；`effectiveValid` 仍然不成立時，才退回既有的漏幀容忍
    （coasting）或判定真的消失，三層邏輯疊在一起。
  - Host mock 測試（38 項，逐行對照 `main.cpp` 實際程式碼謄寫成獨立函式，
    測完再跟原始碼核對一致；測試腳本放暫存目錄未納入 repo）：涵蓋穩定追蹤
    中附近的 `bestSize=1` 候選會被接受且真的更新位置（不是單純 coasting）、
    冷啟動（從沒追蹤過）不接受任何候選、候選太遠時退回 coasting 而不是誤用
    遠處候選、球真的消失（漏幀容忍耗盡）後舊位置附近的候選不會被誤認成
    延續、正常持續偵測不受影響、連續多幀的鄰近候選能讓位置平滑跟著移動。
    另外重新跑了之前三批測試（感測器 dt 修正 36 項、漏幀容忍 39 項、次格點
    內插 11 項）確認這次的改動沒有造成回歸，全數通過（共 124 項）。
  - `pio run -e esp32` 編譯成功；`clang-format -i -style=file` 排版過
    `main.cpp`/`Config.h`/`BallPositionEstimator.h`/`.cpp`。實機驗證
    （`/dev/ttyUSB0`，球在板上）：自動平衡跑 20 秒，165/165 筆 STAT
    `present=1`（100%），傾角 0~13.75 度、伺服角度正常、無 NaN，沒有觀察到
    回歸。**尚未測的情境**：故意拿掉球、確認鏡面殘留不會因為這次放寬而
    變成持續誤判（程式邏輯上 `ballFHasLast` 從沒建立過信任時這個放寬完全不
    會生效，等同回到放寬前的行為，邏輯上有把握，但還沒在這次改動後的韌體
    上實測這個情境）。
  - **2026-12-03（修正，重要）：上面「尚未測的情境」補測後發現這版設計有
    bug，實機確認後已修正。** 拿掉球、用 `t` 指令掃過 9 組傾角（跟
    2026-12-03 稍早那次確認空板基準的方法一樣）：134 筆 STAT 裡
    **28 筆（20.9%）誤判成有球**，而且不是零星單幀，是同一個位置附近連續
    十幾筆卡住不放——比沒做這次放寬之前的空板基準（0.4%）差了兩個數量級。
    - **根因**：原本的設計是「只要候選在附近，不管是不是真的過
      `MIN_ZONES`，都把 `ballMissStreak` 歸零」。鏡面殘留固定不動，一旦
      某一幀湊巧讓它真的通過嚴格的 `MIN_ZONES`（機率雖低但不是
      0，前一則記錄量到約 0.4%），之後只要它持續出現在同一位置（它本來
      就不會動），每一幀都會被軌跡連續性重新確認、`ballMissStreak` 永遠
      歸零，漏幀容忍的倒數永遠不會真的跑完，等於被「鬼球」無限期鎖住——
      比完全不做這個放寬還糟。
    - **修正**：把「真正過 `MIN_ZONES` 的強偵測」跟「軌跡連續性接受的弱
      候選」拆成兩種不同的信任等級——只有前者能把 `ballMissStreak` 歸零，
      後者只能在同一個漏幀容忍倒數視窗內借用（倒數不會被它重置）。鏡面
      殘留這種「永遠停在原地、強度不夠再次通過 `MIN_ZONES`」的候選，最多
      只能撐 `BALL_MISS_TOLERANCE_FRAMES`（3）幀，之後一定會被放掉，不會
      再無限期鎖住；真球只要還在移動、偶爾又能被完整偵測到（實測跟蹤時
      93%+ 都能完整偵測），就能持續把倒數壓回 0，不受影響。`main.cpp`
      把兩層濾波（跳動拒絕＋指數平滑）抽成一個共用的
      `applyRawBallPosition` lambda，給強偵測跟弱候選共用，避免重複程式碼。
    - Host mock 測試重寫（63 項，一樣逐行對照原始碼）：新增「靜止雜訊熱點
      一旦被某一幀誤判通過，最多只能撐 `BALL_MISS_TOLERANCE_FRAMES`
      幀」這個直接對應 bug 的驗證；原本涵蓋穩定追蹤接受鄰近候選、冷啟動
      不接受、候選太遠退回 coasting、真消失後不誤認延續、正常偵測不受
      影響等測試也都更新後重跑一次，連同前面三批（dt 修正 36 項、漏幀
      容忍 39 項、次格點內插 11 項）共 176 項全過。
    - 實機重新驗證：空板掃過同樣 9 組傾角，134 筆 STAT 只剩 **1 筆
      （0.75%）誤判，而且最長連續只有 1 幀**（修正前最長連續十幾幀），
      回到放寬前的基準量級；有球自動平衡跑 20 秒，173/174 筆
      `present=1`（99.4%），無回歸。
    - 過程中一度因為感測器 I2C 接線鬆脫（`在 SDA=GPIO22 / SCL=GPIO21
      找不到 I2C 裝置 0x29`，`IRSensorArray::halt()` 卡死無限迴圈）完全
      讀不到任何序列埠輸出，排查了好一陣子才確認是硬體問題不是這次改的
      程式碼，接好線、重開機後正常——跟這次的邏輯修正無關，記錄下來是因為
      排查過程容易誤導（卡死時序列埠完全沒輸出，一開始會以為是重置時序或
      pyserial 的問題）。
  - **這次的教訓**：拿「會不會被重置倒數」這個狀態機細節來說，光靠
    「候選位置夠近」這一個條件並不足以安全地放寬 `MIN_ZONES`——因為空板
    的鏡面殘留在空間上是穩定的，任何會被它的穩定性鎖住的機制（例如讓它
    不斷重置某個倒數）都可能被放大成永久誤判。這類「弱證據」的放寬規則，
    必須確保弱證據本身無法無限期延續自己的信任，只能在一個由「強證據」
    才能重置的有限視窗內搭便車。
- 2026-12-03（接續）：深入查 `q` 指令「沒有依照目標輸出」的根因，過程中
  意外發現兩個跟偵測/追蹤無關的問題，先記錄這次實際落地的修正；繞圈控制
  本身的結論（前饋在目前伺服解析度下實質無效、閉迴路追蹤快速旋轉目標的
  穩定性問題）屬於分析/診斷性質，尚未定案成具體程式碼修改，不在這裡列。
  - **收斂後再開始轉動**：`q` 指令原本一律從角度 0 開始轉，不管球當下實際
    在哪；`main.cpp` 新增 `orbitSettling`/`orbitSettleStartMs`：下 `q` 後
    先用一般定點回授（沒有前饋、沒有旋轉）收斂到角度 0、半徑為指令值的
    固定點，進入容許誤差（`Config.h` 新增 `ORBIT_SETTLE_TOLERANCE_MM`=5mm）
    或逾時（`ORBIT_SETTLE_TIMEOUT_MS`=6000ms）才真正開始轉動，起始相位
    `orbitStartAngle` 用球當下的實際角度（而不是固定 0）。實機診斷確認這段
    收斂邏輯本身運作正常（球有確實收斂到 5mm 內才觸發轉換），不是後續繞圈
    發散的原因。
  - **修掉一個自己造成的 bug：`q` 模式下 heatmap 完全不更新**。稍早加
    `ODIAG` 診斷輸出時，為了省序列埠頻寬把 `MODE_ORBIT` 的 `DATA`
    輸出整個關掉，討論完診斷結果後忘記還原，導致熱圖、球位置圈、目標
    十字在 `q` 模式下全部停止更新。已移除所有 `ODIAG` 相關程式碼、恢復
    `DATA` 在所有模式下正常輸出。
  - **目標十字改成用韌體回報的真實角度，不再自己用時間猜**。
    `heatmap.py` 原本是「GUI 送出 `q` 指令那一刻」當旋轉起始時間、假設
    從角度 0 開始轉，跟上面「先收斂再轉」的新邏輯對不上（起始時間、起始
    角度都不是送出指令那一刻）。`main.cpp` 的 `printStat()` 新增兩個欄位
    （`orbitSettling`、目前瞬時角度 `orbitAngleDeg`，STAT 27→29 欄），
    `heatmap.py` 的 `STAT_FIELDS` 同步新增 `orbit_settling`/`orbit_angle`，
    畫目標十字時直接讀這兩個欄位（`orbit_settling` 為真時固定畫在角度 0
    的收斂點，否則用 `orbit_angle`），不再用 `self.orbit_t0`/`time.time()`
    推算。
  - 驗證：`pio run -e esp32` 無警告；`ruff format`/`ruff check`/`mypy`
    通過；STAT 格式字串裡的 `%` 轉換數手動核對跟 `STAT_FIELDS`（29 個）
    一致。**感測器在測試過程中又斷線了（I2C 找不到裝置，第二次發生，
    同樣是接線問題、不是這次改的程式碼），沒能在實機上重新確認新的
    `orbit_settling`/`orbit_angle` 欄位輸出跟 heatmap 的目標十字顯示，
    等線接回去後需要補測。**
- 2026-12-03（接續）：熱圖上的球位置圈（原本用 `TEXT` 近白色）跟目標點十字
  （原本用 `ACCENT` 藍色）不好辨認。查 `dist_color()` 才發現不是單純配色
  偏好問題：熱圖本身的距離色階（`stops = [(26,34,52), (44,82,148), ACCENT,
  (232,242,255)]`）就是從深藍漸層到接近白色，而目標十字直接用 `ACCENT`——
  跟色階的其中一個 stop 完全同色，數值算出來對比距離只有 0.1（幾乎等於 0）；
  球圈用的 `TEXT` (238,240,244) 則跟色階最亮的那個 stop (232,242,255) 幾乎
  一樣，球剛好在近距離（亮）格子上時對比距離只剩 12.7，難怪看不清楚。
  - 新增 `BALL_COLOR`（暖橙 255,149,43）、`TARGET_COLOR`（紫紅
    217,90,255），只用在熱圖的球位置圈（`r.ring(..., BALL_COLOR)`）與目標
    十字／外框（`r.ring()`+兩條 `r.line()`，`TARGET_COLOR`），刻意不跟著
    「中性灰階＋單一強調色」的整體原則走——這兩個標記疊在熱圖上，必須跟熱圖
    本身的色域（深藍～白）有明顯色相差異才行。`ACCENT` 本身在其他 UI 元件
    （按鈕、焦點框、連線狀態點等）維持不變，沒有大改全域配色。
  - 驗證：對 `dist_color()` 在 t=0~1 做 2000 點取樣，算每個取樣點跟新/舊
    標記顏色的 RGB 歐氏距離，取最差值——球圈從 12.7 提升到 231.0、目標從
    0.1 提升到 123.4，球跟目標兩個新顏色之間的距離 223.3（彼此也分得開）；
    `ruff format`/`ruff check`/`mypy` 通過；`--demo --snapshot` 截圖確認球
    圈在近距離（亮色）格子上從原本幾乎隱形變成清楚的橘色輪廓。demo 預設
    是「指定傾角」模式，目標十字不會顯示，**沒有截圖直接看到目標十字的
    實際顏色**，只靠上面的數值對比驗證；若要看目標十字可以在 GUI 按 `R`
    進自動平衡模式再觀察。測試腳本放在暫存目錄，未納入 repo。
- 2026-12-04：評估極座標（`q` 的修正模式 1/2）為什麼比卡式座標（模式 0）
  更難控，並新增模式 3「受迫二階震盪」。
  - **極座標較難控的根因**（寫進 `Config.h` 的
    `ORBIT_FEEDBACK_MODE_DEFAULT` 說明，這裡簡述）：(a) 角度/半徑方向用
    `atan2(by,bx)` 算，球越靠近圓心，位置量測噪訊換算成角度誤差被放大
    ≈ atan(噪訊/距離)，圓心是座標奇異點（`ORBIT_CENTER_DEADBAND_MM` 正是
    為了繞開這個問題的補丁，卡式座標沒有這種奇異點）。(b) 真實極座標動力
    學是 `r'' - rθ'² = a_r`、`rθ'' + 2r'θ' = a_θ`（離心、科氏耦合項），徑
    向/切向不是兩個獨立的 1D 系統，但現有控制律把它們當獨立系統各自做
    P/D，等於只在「球當前半徑剛好等於目標半徑」這一個操作點附近線性化，
    離開操作點耦合項就跟著變，不是固定的線性系統。(c) 模式 2 的切向只有
    Kp、沒有 Kd，跟 `ORBIT_RADIAL_KD_DEFAULT` 的既有結論「純 P 沒有阻尼只
    會震盪/過衝」矛盾，阻尼先天不足。(d) 整套控制律是另外獨立寫的（徑向/
    切向增益、自己的濾波狀態），沒有繼承 `MODE_BALL`／模式 0 已經調好、
    驗證過的 kp/kd 穩定性。模式 0 則完全重用既有的 `BalanceController`，
    把「追一個繞圈的目標點」化簡成「追蹤一個已知函式的移動參考點」，動力
    學全程維持線性時不變（LTI），不會有 (a)(b) 的問題；代價是目標轉動快
    時純 P 追一個持續移動的參考天生需要跟增益成反比的穩態相位滯後才有輸
    出，這是模式 0 需要前饋的理由，不是模式 0 本身不穩定。
  - **新增模式 3（受迫二階震盪，driven damped oscillator）**：跟 0/1/2
    完全不同的設計，不疊加前饋，也不讓閉迴路追一個移動的目標點——PID 全
    程只負責把球穩定在固定圓心（跟 `MODE_BALL` 完全相同的回授），旋轉完
    全由疊加在輸出上的開迴路驅動向量 `A·(cosωt, sinωt)` 產生。推導：小角
    度下 `a = gEff·θ`（`gEff = ORBIT_FF_GRAVITY_SCALE·g`，跟既有前饋同一
    個薄殼滾動因子），PID 輸出 `-kp·(x-center) - kd·x'`（ki 在對稱運動下
    平均誤差趨近 0，忽略）代入後，球在圓心附近的位移滿足標準受迫阻尼震盪
    方程，自然頻率 `ωn=sqrt(gEff·kp_rad)`、阻尼 `2ζωn=gEff·kd_rad`，穩態
    振幅 `R = gEff·A_rad / sqrt((ωn²-ω²)² + (2ζωn·ω)²)`；給定想要的半徑
    跟週期即時用目前的 `pid.kp/pid.kd` 反解驅動角度 `A`，改 kp/kd 會自動
    跟著變，不需要另外調。`main.cpp` 新增對應分支（settle 階段改收斂到圓
    心本身、`q` 的模式參數允許填 3），`Config.h` 寫了完整推導與限制。
  - **重要修正（寫 Config.h 說明時先錯了一次）**：一開始以為這個模式的
    優勢是「共振放大」，host 端用 RK4 數值積分真正的運動方程（不是只檢查
    代數公式自洽）驗證時發現：這個優勢只有阻尼係數 `ζ=(gEff·kd_rad)/(2ωn)
    < 1/√2`（欠阻尼）才成立；用目前驗證過的預設增益（kp=0.12, kd=0.06）
    算出來 `ζ≈0.88`（過阻尼），對頻率是單調遞增、根本沒有共振峰。真正的
    優勢跟共振無關，是驅動角度的量級：模式 0 的純前饋只補償向心加速度
    `ω²R`，半徑小、週期長時這個加速度可以任意小（例如半徑 5mm/週期 3s 只
    需要 0.21°，低於實測的伺服解析度 ~0.5°）；模式 3 的驅動角度是在對抗
    閉迴路本身的彈簧項 `kp·R`（跟「把球維持在偏離圓心 R 的靜止位置」需要
    的傾角同量級），同一案例算出來是 0.74°，即使在過阻尼、沒有共振加成
    的情況下也還是比純前饋高 3 倍以上、落在伺服解析度之上——這才是真正解
    決「模式 0 前饋在小半徑/長週期下趨近 0」問題的機制。已更正 `Config.h`
    的說明文字，不再宣稱「預設增益下有共振放大」。
  - Host 端驗證（RK4 數值積分真正的二階 ODE，不是只驗代數公式反解自洽，
    共 18 項檢查全過，測試腳本放暫存目錄未納入 repo）：5 組不同
    (kp,kd,半徑,週期) 下，積分出的穩態半徑跟指令半徑誤差皆 <3%、軌跡接
    近圓（忽略剛啟動的暫態）；確認預設增益 ζ≈0.88>0.707（過阻尼，無共振
    峰）；人為調低 kd（ζ=0.146，欠阻尼）確認共振點附近所需驅動角度確實
    比兩側小（驗證公式本身正確抓到共振，上一條不是公式寫錯）；相位落後
    公式跟積分量到的實際相位落後一致（誤差 <5 度）；驅動角度超過
    `maxTilt` 時正確被夾限。
  - `pio run -e esp32` 編譯成功；`clang-format -i -style=file` 排版過
    `main.cpp`/`Config.h`。
  - **實機初步驗證**（`/dev/ttyUSB0`，已上傳，**當時平台上沒有球**）：
    送 `q 15 3 3` 後觀察 STAT 20 秒，175 筆全數格式正確（30 欄）、伺服角
    度全程在 0~180 內無 NaN；`present` 全程 0（沒有球，符合預期）；
    `orbitSettling` 在開頭約 4.4 秒維持 1（收斂階段，因為沒有球永遠達不
    到容許誤差）、超過 `ORBIT_SETTLE_TIMEOUT_MS`=6000ms 後正確逾時轉為
    0；之後 `orbitAngleDeg` 平滑遞增（每個 STAT 間隔約 +13.7 度，跟週期
    3s、ω=120°/s、STAT 間隔 ~114ms 吻合，無跳變/NaN）；`tiltTheta` 全程
    維持 0（沒有球時驅動項不疊加，不會盲開，符合設計）；送 `l` 正常回到
    水平（117.5/112.0/109.5）。這次只確認了「沒有球時的安全行為」跟
    STAT／相位推進的結構正確性，**還沒有放球做真正的動態驗證**（實際穩
    態半徑是否跟指令相符、要不要為了共振效果另外調一組較欠阻尼的增益），
    待使用者放球後補測。
- 2026-12-04（接續）：`q` 指令的說明太長，拆成多行；順便補了放球之後的
  受迫二階震盪動態驗證（上一則記錄待補的部分）。
  - **`q` 說明換行**：原本 `main.cpp` 的 `q` 說明是單一一行 `Serial.println`
    （含模式 0~3 的完整列表），超過 300 字元，`pio device monitor` 裡要
    橫向捲動才看得完，`heatmap.py` 的韌體訊息卡片過去還會在 140 字元處
    硬截斷，看不到後半段。拆成三行：指令+參數格式一行、模式 0/1/2 一行、
    模式 3 一行（分別 62/46/45 字元，跟其他指令的說明長度相近）。
  - **`heatmap.py` 一併移除 140 字元硬截斷，改成依卡片實際寬度換行**：
    不是只為了 `q` 這一行，是通用機制——`center()` 原本 `r.text(ln[:140],
    ...)` 會把超過 140 字元的訊息直接砍掉看不到；改成用既有的
    `wrap_text()`（原本只用在懸停提示）把每則訊息依卡片寬度拆成多個視覺
    行，捲動/拉桿的 `total`/`max_scroll` 也改成以視覺行數（而不是原始訊
    息筆數）計算，否則换行後行數變多，捲動量會算錯。Host 端測試（11 項，
    用 `SDL_VIDEODRIVER=dummy` + 真正的 `pygame.font` 量測寬度、呼叫真正
    的 `wrap_text()`，測試腳本放暫存目錄未納入 repo）：短訊息維持一行、
    長訊息依寬度正確拆行且拆行後接回去跟原文一字不差（確認是換行不是截
    斷）、每行像素寬度不超過可用寬度、混合長短訊息時視覺行數正確多於原
    始訊息筆數。
  - `pio run -e esp32`、`ruff format`/`ruff check`/`mypy` 皆通過；已上傳
    實機，送 `?` 確認 `q` 說明確實拆成三行且長度跟其他指令相近。
  - **受迫二階震盪動態驗證補測**（`/dev/ttyUSB0`，**這次平台上真的有
    球**）：送 `q 15 3 3`，觀察 25 秒。結果跟 host 端 RK4 線性模型預測
    **不符**：量到的球到圓心距離在 2~50mm 之間大幅波動（平均 24.24mm，
    跟指令的 15mm 差很多），球角度跟指令角度沒有收斂成固定的相位差（跟
    公式預測的穩態相位落後 58.4° 不一致，兩者持續飄移、沒有鎖相）；
    `theta` 在過程中到過 6.12°（理論驅動角度只需要 2.21°，代表 PID 回授
    項本身的修正量跟驅動項同量級甚至更大，疊加後已經不是小訊號線性系統
    的行為）；`tiltPhi` 在連續的 STAT 樣本間跳動劇烈（例如 281.6°→61.9°
    →218.0°→48.0°，100ms 內跳超過 100 度，遠超過驅動本身每 100ms 只應
    該轉 12 度的量），不像是平滑旋轉的驅動向量主導，更像是 PID 回授項
    （球真的被甩出去後，位置/速度量測本身的噴流）蓋過了驅動項；`l` 指令
    送出後球仍帶著動量往外飄（19→21→25→35mm）最終離開感測器視野
    （`present` 變 0），應該是真的被甩出盤面或接近盤緣。
  - **結論**：這個模式的線性模型（host 端 RK4 數值積分驗證過，誤差
    <3%）只在小訊號範圍內成立；實機在這組參數（半徑 15mm、週期 3s、預設
    PID 增益）下球的實際位移/速度已經大到讓線性假設失效（`sinθ≈θ` 的小
    角度近似、PID 回授跟驅動項線性疊加不互相干擾等假設都可能被打破），
    導致實際行為跟模型預測的穩態橢圓軌跡不符，目前這組參數**不能視為已
    驗證可用**，需要先嘗試更小的半徑/更保守的參數再逐步放大，或考慮替
    驅動項加一個基於量測半徑的慢速閉迴路修正（目前是純開迴路），才能收
    斂到預測的穩態軌道而不是像這次一樣持續偏離。`Config.h` 原本的說明
    已經寫了「模型跟實際偏差多少還沒有實機數據，需要上機驗證」，這次驗
    證的結果就是：偏差很大，不是小修正可以忽略的量級。
- 2026-12-04（接續）：修正 `heatmap.py` 渲染阻塞（使用者回報），根因是
  上一則記錄「韌體訊息改成依卡片寬度換行」那次改動自己造成的效能回歸。
  - **根因**：`center()` 裡新加的換行邏輯，每一幀都對 `log`（最多 200
    筆）全部呼叫一次 `wrap_text()`——這個函式是逐字呼叫 `r.measure()`
    （pygame 字型量寬）判斷要不要斷行，200 筆訊息、每筆數十字元，等於
    每幀幾千次字型量測呼叫。實測（真實視窗、真實 moderngl context，機器
    有 X session 所以這次直接開程式測）：log 塞滿 200 筆較長訊息時，單
    純這段換行耗時約 93ms/frame，把 FPS 鎖在 10 左右（`clock.tick(60)`
    只能在幀耗時低於 16.7ms 時補滿到 60，補不滿只會跑多快算多快）——這就
    是「渲染阻塞」的來源，不是別的子系統（序列埠讀寫在背景執行緒，沒有
    卡住主迴圈）。
  - **修正**：新增 `self.log_wrap_cache`（`(訊息文字, 換行寬度) -> 換行
    後的多行列表`），每幀只對「真的沒算過的 (訊息, 寬度) 組合」呼叫
    `wrap_text()`，其餘沿用上一幀結果；因為 `log` 只會在尾端新增、新訊息
    很少（相對 60fps 來說），每幀通常只有 0~1 筆真正需要重新計算。每幀
    重建成只含目前 `log` 內容的新 dict，捲出 200 筆視窗外的舊訊息會自然
    從快取消失，不會無限增長；寬度改變（視窗縮放）時 key 跟著變，自動
    重新計算，不會沿用錯的換行。
  - **過程中意外抓到一個會導致直接崩潰的命名衝突 bug**：`center()`
    方法裡原本就有一個代表「卡片能顯示幾行」的整數變數 `rows`
    （`rows = max(0, int(body_h // lh))`），我在加換行迴圈時圖方便也取名
    `rows`（存某一筆訊息換行後的字串列表），迴圈跑完後外層的 `rows` 已
    經被迴圈裡的 list 蓋掉，執行到 `max_scroll = max(0, total - rows)`
    會丟 `TypeError: unsupported operand type(s) for -: 'int' and 'list'`
    直接崩潰——這不是理論推演，是真的用真實 App/Renderer（`moderngl`
    context）渲染驗證效能改善時觸發的，所以才發現；改名成 `ln_rows` 解
    決。這代表上一則記錄「11 項 host 端測試」雖然驗證了換行邏輯本身正
    確，但測試用的是獨立函式、沒有複製 `center()` 裡原本就存在的同名變
    數，沒測到這個命名衝突——之後類似「在既有方法裡插入一段迴圈」的改
    動，應該更注意跟外層既有變數的命名是否衝突，光靠抽出來的獨立邏輯測
    試不夠。
  - 驗證：這台機器這次有實體 X session（`DISPLAY=:0`），所以直接開真的
    `App`/`Renderer`/`moderngl` context（不是 `SDL_VIDEODRIVER=dummy` 的
    純字型量測）量測：log 塞滿 200 筆長訊息時，修正前單獨換行那段
    93ms/frame，修正後整個 `frame()`（含換行、熱圖、三欄面板全部一起算）
    只要 8.97ms/frame，遠低於 60fps 的 16.7ms 預算；另外跑了 11 項純邏輯
    測試（快取命中後幾乎免費、新增 1 筆訊息只有那 1 筆重算、捲出視窗的
    舊快取會自動消失、寬度改變會正確重新計算）全過；空 log、三種視窗尺
    寸縮放（900x600/1920x1080/640x480）渲染皆無例外；`--demo --snapshot`
    截圖確認換行後的文字正常顯示、捲軸正確出現、沒有裁切或亂碼。
    `ruff format`/`ruff check`/`mypy` 通過。測試腳本放在暫存目錄，未納入
    repo。
- 2026-12-04（接續）：精簡 `main.cpp`/`Config.h` 等主要檔案的註解（使用者
  要求），只留下重要說明。這些檔案累積了大量逐次修正的歷程敘述（「實測
  ...」「2026-xx-xx（撤回）...」等），多半已經完整記錄在本檔的開發歷程
  裡，程式碼內的註解不需要重複一次，只需要留下「現在為什麼是這樣」。
  - `Config.h` 433→312 行（-28%）：拿掉逐次修正的敘事（哪天改了什麼、
    調過哪些中間值、為什麼後來撤回），只留最終結論與必要的物理/數值推
    導（例如受迫二階震盪模式的公式、伺服角度三層範圍的關係、高度鏡像的
    原因）。常數本身與數值完全沒動——改完後逐行比對 `git diff` 確認只有
    註解變動（唯一例外是 `BOUNCE_MIN/MAX_FLIGHT_MS` 兩行被移到更合適的
    位置，數值不變）。
  - `main.cpp`：精簡了 orbit 全域變數宣告處的設計敘事、球追蹤狀態機裡
    「鬼球」bug 的修復敘事（原本十幾行的除錯過程，留重點：只有強偵測能
    重置漏幀倒數，否則靜止雜訊會被無限期重新確認）；順便修正一處已過時
    的 `q` 指令錯誤訊息（還停留在「模式 0/1/2」沒跟上後來新增的模式 3）。
  - `BalanceController.h`/`BallPositionEstimator.h` 做了小幅修剪；
    `lib/*.cpp`（`IRSensorArray`、`PlatformKinematics`、`ServoMotor`）跟
    `BallPositionEstimator.cpp` 檢查過，本來就夠精簡，沒有大改。
  - 驗證：`pio run -e esp32` 成功（flash 用量幾乎不變，確認只動註解）；
    `git diff` 逐檔排除註解行後，`Config.h` 只有那處常數搬移、
    `main.cpp` 的非註解差異全部對應到既有功能（受迫震盪模式、`q` 說明
    換行）或這次順便修的過時錯誤訊息、兩個 lib 的 `.h` 無任何非註解差
    異；`clang-format -i -style=file` 排版過全部改動的檔案。
- 2026-12-08：`v`（MODE_HOP）與 `j`（MODE_BOUNCE）新增每顆伺服各自的延遲參
  數，讓三顆伺服因為實際反應速度不同造成的不同步可以用延遲補償對齊。
  - `Config.h` 新增 `MOTOR_BOUNCE_DELAY_MS[3]`（索引對應 `SERVO_CHANNEL`，
    單位毫秒，預設 `{0,0,0}` 即維持原行為）與 `MOTOR_BOUNCE_DELAY_MAX_MS`
    （延遲緩衝區上限，500ms，超過會被夾限）。
  - `main.cpp` 新增 `ServoDelayLine`（每顆伺服一份時間戳+角度的歷史環狀緩
    衝區）：`applyTilt()` 新增 `useMotorDelay` 參數（預設 false，只有
    `MODE_HOP`/`MODE_BOUNCE` 的呼叫傳 true），為 true 時把算出來的伺服角
    度先寫入緩衝區，再依各腳的 `MOTOR_BOUNCE_DELAY_MS` 取出「`now - 延遲`
    時間點」最後已知的角度送出；其他模式（`t`/`w`/`q` 等）完全不受影響
    （`useMotorDelay` 預設 false，行為跟改之前一樣）。歷史不夠長時（剛進
    入模式或延遲剛調大）回傳最舊的已知值，不會提前跳到還沒延遲完的角度。
  - 驗證：`pio run -e esp32` 無警告；host 端獨立測試（5 項，逐行複製
    `ServoDelayLine` 的邏輯，測試腳本放暫存目錄未納入 repo）：延遲 0 時
    即時跟隨、固定延遲能還原「延遲毫秒前」的角度、歷史不足時停在第一個
    指令、三腳延遲互相獨立、延遲等於緩衝區上限時不溢位，全數通過；
    `clang-format -i -style=file` 排版過 `main.cpp`/`Config.h`。**尚未
    實機驗證**：預設延遲為 0（不影響現有行為），實際要補償多少毫秒需要
    上機量測三顆伺服的實際反應速度差異後再填入 `MOTOR_BOUNCE_DELAY_MS`。
- 2026-12-08（接續）：把馬達延遲改成執行中可調（原本只能改 Config.h 重燒
  錄），並在 heatmap.py 加上對應的控制卡片。
  - `Config.h` 的 `MOTOR_BOUNCE_DELAY_MS` 改名為 `MOTOR_BOUNCE_DELAY_MS_
    DEFAULT`（只當開機預設值）；`main.cpp` 新增可變全域
    `motorBounceDelayMs[3]`（開機用這組預設值初始化，不存 NVS，重開機
    回到預設），`applyTilt()` 改讀這個變數。新增 `y` 指令：
    `y 腳1延遲 腳2延遲 腳3延遲`（毫秒，索引為腳序而非 PCA9685 channel，
    對應使用者先前問過的「channel 0 的馬達變慢該怎麼調」那次釐清），超出
    `MOTOR_BOUNCE_DELAY_MAX_MS` 會被拒絕；`printStat()`／`STAT_FIELDS`
    新增 `bdelay1/2/3` 三欄（27→29→32，與 `orbit_settling`/`orbit_angle`
    銜接）。
  - `heatmap.py` 右側第二欄新增「馬達延遲（v / j）」卡片（三個 stepper +
    步進切換按鈕 5/10/25/50ms），用法跟 PID／濾波卡片一致；`DemoLink`
    同步支援 `y` 指令與 `self.delay` 狀態、`_run()` 的 STAT 組裝補上
    `orbit_settling`/`orbit_angle`/`bdelay1-3`（原本的 27 個值少於
    `STAT_FIELDS` 新的 32 個，`zip()` 會截斷、其餘欄位在 demo 模式下讀不
    到，所以把原本就缺的 `orbit_settling`/`orbit_angle` 一併補上，否則新
    欄位會對不齊）。
  - 第一版誤把「如果空間不夠才拿掉」理解成直接拿掉：把「伺服角度與原點」
    卡片裡三顆伺服角度的 +/- 微調整個移除、只留「寫入原點」／「還原」。
    使用者看過後指出做反了——實測空間其實夠（`--demo --snapshot` 顯示
    兩張卡片都放得下，連下方的提示卡都還留著），於是把 `sv0~2` 的
    stepper 迴圈、`step` 按鈕、`self.servo_step`、`HINTS["sv"]`/
    `HINTS["step"]` 全部還原，「馬達延遲」卡片維持接在後面，兩張卡片都
    保留。教訓：使用者說「如果 A 不夠可以拿掉 B」時，先確認 A 真的不夠
    （例如跑一次 `--demo --snapshot` 量版面），不要預設一定要二選一。
  - 這次編輯 `script/heatmap.py` 時背景 job 的 harness 擋下了直接編輯（先
    前改 `main.cpp`/`Config.h` 沒被擋），問過使用者後用本檔已記錄的暫時
    做法處理：建立 worktree、把當時 main 上未提交的改動複製進去、在
    worktree 裡完成並驗證、再複製回 main、刪除 worktree。
  - 驗證：`pio run -e esp32` 無警告；`ruff format`/`ruff check`/`mypy`
    通過；`--demo --snapshot` 確認卡片版面正常、數值正確顯示；獨立腳本
    測試（測試腳本放暫存目錄未納入 repo）：`y` 指令的合法/超出範圍/負值
    三種情況、`STAT_FIELDS` 與組裝的 32 個值對齊、`DemoLink` 跑 1.5 秒
    （含切換到閉迴路繞圈模式）無例外、送 `y` 指令後 STAT 立即反映新值。
    **尚未實機驗證**：`y` 指令與 GUI 卡片都還沒在真的 ESP32 上測過。
- 2026-12-08（接續）：使用者指出前一版把「如果空間不夠才拿掉」誤解成直接
  拿掉——實測空間其實夠，已把「伺服角度與原點」卡片的三顆角度 +/- 微調、
  `step` 按鈕、`self.servo_step`、`HINTS["sv"]`/`HINTS["step"]` 全部還原，
  跟新增的「馬達延遲」卡片一起保留（`--demo --snapshot` 確認兩張卡片都放
  得下，提示卡也還在）。教訓記在上一則的「2026-12-08（接續）」結尾，這裡
  不重複。
- 2026-12-08（接續）：`j`（MODE_BOUNCE）只用一段距離區間的資訊來估測球位
  置，並提供一組獨立的強度門檻（距離變遠訊號會變弱）。
  - `Config.h` 新增 `BOUNCE_BALL_DIST_MIN/MAX_MM`（預設 100~200mm，起始猜
    測，需上機依安裝高度調整）與 `BOUNCE_BALL_MIN_PEAK_LOG10_4X4/8X8`
    （預設先等於一般的 `BALL_MIN_PEAK_LOG10_4X4/8X8`，偵測不到遠端的球時
    可調低）。
  - `BallPositionEstimator::estimate()` 新增 `overrideMinPeak`/
    `minPeakOverride` 參數（預設 false/0，其他呼叫端完全不受影響），為
    true 時取代依解析度選的一般門檻。
  - **走過一次錯誤設計，記錄下來避免重蹈覆轍**：原本想在丟進
    `estimate()` 之前，把距離窗外的格子 `grid_strength` 直接歸零（當成
    無效區域）。Host 端測試（直接編譯真正的 `BallPositionEstimator.cpp`
    驗證，不是只測代數）抓到這樣會壞：`estimate()` 內部的背景門檻是
    「背景最低 1/8 百分位 + rise」，若窗外剛好把所有背景都清空、只剩球
    本身，背景百分位會從球自己的訊號裡取樣，導致門檻跟著球的峰值一樣
    高，反而把球自己也擋掉（對應測試腳本的案例 3）。改成**事後過濾**：
    正常呼叫 `estimate()`（背景統計不受影響），只在算完之後，用
    `est.distMm`（候選位置的加權平均距離）判斷是否落在
    `BOUNCE_BALL_DIST_MIN/MAX_MM` 內，不在範圍內就把 `est.bestSize` 與
    `est.valid` 都清零——這樣下游的軌跡連續性（弱候選）判斷也不會誤用。
    只在 `MODE_BOUNCE` 套用，其他模式完全不受影響。
  - `main.cpp` 在呼叫 `estimator.estimate()` 時傳入 bounce 模式的
    `overrideMinPeak`/`minPeakOverride`；呼叫後加上面說的事後距離過濾。
  - 驗證（host 端，直接編譯真正的 `BallPositionEstimator.cpp`/`Config.h`，
    用假的 `Arduino.h` stub，測試腳本放暫存目錄未納入 repo）：5 項，含
    上面提到的「先遮罩會壞」對照案例、非 bounce 模式不受影響、窗內候選
    維持有效、窗外候選（即使一般偵測邏輯判定有效）被事後擋下、窗外的弱
    候選 `bestSize` 也被清零、`minPeak` 覆寫本身獨立驗證（一般門檻擋下
    但覆寫後放行）；`pio run -e esp32` 無警告；`clang-format -i
    -style=file` 排版過四個檔案。**尚未實機驗證**：100~200mm 的距離窗與
    門檻覆寫預設值都只是起始猜測，需要上機依實際安裝高度與彈跳幅度調整。
- 2026-12-09：新增 host 端鏡頭球位置追蹤（`script/camera_ball/`），跟既有
  ToF（`lib/BallPositionEstimator`）並存、可用韌體指令切換，依據：使用者有一
  顆 720p30fps 的 USB 攝影機，用二值化（而非 ToF 的強度區塊）輸出球心，想讓
  這個當第二種球位置依據。架構決定（先問過使用者）：二值化處理跑在 host 端
  （Python，而非 ESP32 端），理由是 ESP32 做即時影像處理不現實；兩種來源並
  存、可切換，而不是整個取代 ToF，所以設計成跟 `Mode` 正交的 `BallSource`
  開關，兩者共用同一份 `BalanceController`/運動學/伺服輸出。
  - **先搜尋 dev 機器上實際接了什麼鏡頭**：一開始 `lsusb`/`/dev/video0~3`
    只看到筆電內建的兩顆鏡頭（ACER HD User Facing 對著臉、Integrated Webcam
    HD 對著天花板），都不是專案要用的那顆；使用者說「現在正對著黃色的衛生
    紙包」，用 `ffmpeg`（這台機器沒裝）改用 `python3 + opencv-python-headless`
    （先裝這個只是為了截圖診斷，正式套件改用非 headless 版）抓畫面比對，
    確認 `/dev/video2`（Microdia Integrated Webcam HD，VID:PID 0c45:64ab）
    才是目標鏡頭。接著發現用預設格式（YUYV）開啟只回報 10fps，改用
    `cv2.CAP_PROP_FOURCC` 設成 MJPG 後實測 60 幀跑 2.00 秒、穩定 30.0 fps，
    才是使用者說的「720p30fps」。
  - 韌體（`include/Config.h`、`src/main.cpp`）：新增 `enum BallSource{
    BALL_SOURCE_IR, BALL_SOURCE_CAMERA}`、全域 `ballSource`（預設 IR）、
    `camBall`/`camFrameMs`/`camLastMsgMs`。新增兩個指令：`i ir`/`i cam` 切換
    來源；`e x y`/`e none` 由 host 持續推送偵測結果（已是平台座標 mm，刻意
    不套用 `sensorToPlatform()` 的旋轉/翻轉——那是 ToF 感測器座標專用的轉
    換，鏡頭是另一個完全獨立的感測器，透視校正本身已經做完全部座標轉換）。
    `Config.h` 新增 `CAMERA_BALL_TIMEOUT_MS`（500ms）：太久沒收到任何 `e`
    指令（不論有沒有球）視為 host 斷線，強制球不在，避免卡在最後一次「有
    球」的狀態。`loop()` 原本算 `present`/`px`/`py`/`newBallSample`/`measDt`
    那段改成依 `ballSource` 二選一（IR 走原本的 `sensorToPlatform`+兩層濾
    波，鏡頭直接用 `camBall`），之後的 PID/`MODE_ORBIT`/`MODE_BOUNCE` 等完
    全不用改，因為它們本來就只依賴這幾個算好的值，不管來源。IR 感測器讀取
    仍然照常執行（DATA 熱圖輸出、`irBall` 更新都不受影響），只是切到鏡頭
    來源時不會被拿去餵 PID，切回 `i ir` 不需要重新初始化。`printStat()`／
    `STAT_FIELDS` 新增 `ballSource` 欄（32→33，接在 `bdelay3` 後面）。
  - `script/heatmap.py`：只加了 `STAT_FIELDS` 的 `ball_source`、「02 球位
    置」卡片新增「來源」這一行、`DemoLink` 補上 `i`/`e` 指令模拟（`i cam`
    後不再跑自己的球物理模擬，位置直接採用 `e` 指令注入的值，`i ir` 切回
    時恢復原本的自主球物理），讓既有的 demo 測試與 STAT 解析不會因為少一
    個欄位而跳脫同步。**沒有**在 `heatmap.py` 裡做鏡頭預覽或控制卡片——
    鏡頭追蹤是獨立的 `camera_ball` 套件，跟 `heatmap.py` 走不同的序列埠連
    線，兩者不能同時佔用同一個序列埠，所以目前是兩個獨立工具，沒有整合
    成單一 GUI。
  - `script/camera_ball/`（新套件，不 import `heatmap.py`、不依賴 pygame/
    moderngl，只用 opencv-python + pyserial，避免被 GUI 的重量級依賴拖
    住）：`tracker.py`（`BallTracker`：開鏡頭、灰階二值化/Otsu、形心偵
    測）、`calibration.py`（`Calibration`：像素→平台 mm 的 homography，
    `cv2.findHomography`，校正點的 mm 座標跟 `g`/`t` 指令同一套，盤面中心
    為原點，這樣鏡頭量到的位置才能直接接上現有 PID）、`serial_link.py`
    （`FirmwareLink`：跟韌體的最小序列埠橋接，`find_port()` 偵測邏輯抄自
    `heatmap.py` 但獨立實作，避免耦合）、`__main__.py`（`python -m
    camera_ball` 的 CLI：`--calibrate` 進互動式校正，把球放到已知 mm 座標、
    在預覽視窗按 SPACE 記錄，至少 4 點；之後直接開始追蹤並送 `i cam`+持續
    `e x y`）。`script/requirements.txt` 新增 `opencv-python`（**不是**
    `opencv-python-headless`——互動校正需要 `cv2.imshow`，headless 版沒有
    GUI 支援）。`mypy` 遇到 cv2 的 `VideoWriter_fourcc` stub 缺漏（這個版
    本的 cv2 附完整 `py.typed`/`.pyi`，但該屬性沒宣告在 stub 裡，實際模組
    裡確實存在），用該行的 `# type: ignore[attr-defined]` 處理，沒有動
    `mypy.ini`（`ignore_missing_imports` 對「stub 存在但缺一個屬性」沒用，
    只對「完全沒有 stub」有用，試過會留下無效設定，已還原）。
  - 驗證：`pio run -e esp32` 無警告；`ruff format`/`ruff check`/`mypy` 全部
    通過（含新套件）。host 端用合成影像測試二值化＋形心（50 組隨機球位
    置/大小/雜訊，2 像素誤差內全過）、homography 校正 round-trip（含存
    檔/讀檔、未校正時正確丟 `RuntimeError`、點數不足正確丟 `ValueError`）；
    `DemoLink` 的 `i`/`e` 指令與 STAT 組裝跑過一次確認不崩潰、欄位對齊。
    **真的用這台機器上 `/dev/video2` 的實體鏡頭**跑過 `BallTracker.detect()`
    與完整的 `run_tracking()` 迴圈（`--dry-run`，含開/關預覽視窗兩種情況各
    跑數秒），沒有崩潰；但鏡頭在測試過程中被移動了好幾次（一度對著衛生紙
    包、一度對著天花板），不是固定對著平衡球平台，所以這次只能確認程式碼
    本身能跑、不會崩潰，**無法確認在實際平台場景下二值化門檻/面積篩選參數
    的實際效果**，也**完全沒有實機接 ESP32 測試過 `i`/`e` 指令**（這台 dev
    機器上沒有接開發板）。
  - **尚待使用者在真實平台上做的事**：(1) 用 `python -m camera_ball
    --list-devices` 確認鏡頭裝置路徑；(2) 接上 ESP32，跑
    `python -m camera_ball --calibrate` 做一次互動校正（需要先決定球在二值
    化畫面裡是「亮」還是「暗」，調整 `--threshold`/`--invert`，預設的 Otsu
    自動門檻在背景複雜時可能選錯目標——這次合成測試的背景是均勻的，實測
    平台背景如果不均勻，Otsu 不保證能正確切出球，必要時改用固定
    `--threshold`）；(3) 確認 `--min-area`/`--max-area`（預設 50~200000 像
    素平方）符合球在畫面中的實際大小；(4) 確認校正完成後送 `i cam` 能讓
    `heatmap.py`（或 `s`/STAT）顯示 `ball_source=1` 且位置合理；(5) 一次只
    能有一個程式接序列埠，鏡頭追蹤跟 `heatmap.py` 監控不能同時開。
  - 這次編輯 `script/heatmap.py` 與新增 `script/camera_ball/` 時背景 job 的
    harness 又擋下了 `script/` 下的直接編輯（跟 2026-12-08 那次一樣，只有
    `script/` 被擋，`src/main.cpp`/`include/Config.h` 沒有），問過使用者後
    一樣用 worktree 處理：建 worktree、把 main 上當時未提交的四個檔案
    （`include/Config.h`、`src/main.cpp`、已經在 main 完成的那兩個）複製進
    去、在 worktree 裡完成 `heatmap.py`/`requirements.txt`/新套件的編輯與
    驗證、再把全部結果複製回 main、刪除 worktree。
- 2026-12-09（接續）：`camera_ball` 改用彩度（色相）辨識取代灰階亮度門檻，
  並新增三個即時預覽視窗（原始畫面／二值化後遮罩／標註球位置）。使用者看過
  上一版後提出兩個改動：(1) 換成色相辨識——起因是當時用這台 dev 機器的鏡頭
  對空景做二值化測試時，Otsu 自動門檻會選到畫面裡最亮的物體（辦公室天花板
  的窗戶），而不是實際目標物（黃色衛生紙包），證實純亮度門檻在背景明暗不均
  時不可靠；(2) 希望能直接看到原始畫面、二值化畫面、標註出球位置的畫面，不
  只是追蹤時才看得到。
  - `tracker.py` 的 `BallTracker.binarize()` 整個換掉：拿掉 `threshold`/
    `invert` 參數，改成 `hue`/`hue_tolerance`/`sat_min`/`val_min`——轉
    HSV 後，用跟目標色相的環狀距離（`min(|h-hue|, 180-|h-hue|)`，避免紅色
    這種跨在 hue=0/179 兩端的顏色被切成兩塊）配合飽和度/明度下限決定要不要
    算進遮罩，而不是單純比較哪邊比較亮。新增 `set_color_from_bgr()`：給一個
    BGR 樣本（例如使用者點在球上的一點）換算成 hue 並設定。新增
    `color.py` 的 `ColorProfile`（存檔/讀檔 hue/hue_tolerance/sat_min/
    val_min），刻意跟 `calibration.py` 的幾何校正分開存成兩個檔案
    （`color.json`/`calibration.json`）——換一顆顏色不同的球、或光源變了，
    只需要重做顏色校正，不必重做位置校正，反之亦然。
  - `__main__.py` 新增 `run_color_pick()`：開一個視窗，滑鼠左鍵點哪裡就取樣
    那個像素當目標色相，即時用新色相重算遮罩讓使用者馬上看到效果，覺得可以
    再按 SPACE 存檔、ESC 放棄（還原成呼叫前的設定）。跟位置校正
    （`run_calibration()`）一樣，沒有顏色設定檔時啟動會自動進這個流程；也可
    以用 `--hue`/`--hue-tolerance`/`--sat-min`/`--val-min` 直接從指令列指
    定、跳過點選。EOF（非互動環境，例如用 `timeout` 跑測試時沒有終端機可輸
    入）在位置校正的 `input()` 已經處理過，這次重新確認同一個 try/except
    仍然涵蓋新流程（顏色校正本身不經過 `input()`，不受影響）。
  - 新增共用的 `_show_views()`：追蹤迴圈、顏色校正迴圈、位置校正迴圈三處都
    呼叫它，同時開三個視窗——`camera_ball raw`（原始畫面）、`camera_ball
    mask`（二值化後的遮罩）、`camera_ball annotated`（標註出算出的球位
    置，圈出輪廓＋十字標記形心＋文字說明目前狀態）。之前只有追蹤迴圈開兩個
    視窗（標註畫面＋遮罩），現在三個迴圈都一致、都多一個原始畫面視窗。
  - 修了一個寫 `set_color_from_bgr()` 時的型別錯誤（`mypy` 抓到）：一開始
    寫成 `np.uint8([[list(bgr)]])`——`np.uint8` 是純量型別的建構子，不是
    陣列建構子，餵巢狀 list 進去不會得到預期的 1x1x3 陣列，`cv2.cvtColor()`
    後續呼叫的型別也對不上。改成 `np.array([[bgr]], dtype=np.uint8)` 才是
    正確建立陣列的寫法。
  - 驗證：`ruff format`/`ruff check`/`mypy` 全部通過（7 個檔案）。合成影像
    測試（亮背景＋低飽和度的乒乓球大小橘色球，確認不會誤判成球；hue 環狀邊
    界測試，紅色球 hue≈0 時偵測位置誤差 <2 像素；未設定顏色時 `detect()`
    正確丟出 `RuntimeError`；`ColorProfile` 存檔/讀檔 round-trip 正確）。
    **真的用這台機器上 `/dev/video2` 的實體鏡頭**分別跑過：(a) 已有顏色/
    位置校正檔、`--dry-run` 開三視窗追蹤迴圈 4 秒無例外；(b) 刻意指向不存
    在的顏色設定檔，觸發 `run_color_pick()` 的互動迴圈（含滑鼠回呼、即時遮
    罩重算）跑 4 秒無例外。這台機器上沒有一顆顏色固定、確實是球的物體可以
    實際點選測試完整的「選色→看到遮罩正確圈出球→確認」流程，**色相/飽和
    度/明度的預設值（`hue_tolerance=12`、`sat_min=80`、`val_min=60`）都只
    是起始猜測**，上機時請用 `--pick-color` 的即時遮罩預覽確認圈得準不準，
    太鬆（遮罩圈到背景）就調高 `--sat-min`/`--val-min` 或調低
    `--hue-tolerance`，太嚴（球本身被遮罩漏掉一角）就反過來調。
- 2026-12-09（接續）：`camera_ball` 預設關閉自動對焦/曝光/白平衡，起因是
  使用者問「能不能把自動對焦和曝光關掉撇除干擾」——這三個自動控制都會讓
  畫面在偵測過程中自己變動（對焦呼吸、曝光/色溫飄移），對依賴固定色相判斷
  的二值化來說是雜訊，順便一併處理了白平衡（同樣會讓色相飄移，雖然使用者
  沒直接問，但屬於同一類問題）。
  - 這次要做實機測試時發現這台 dev 機器上，先前測試用的 Microdia 外接鏡頭
    （`/dev/video2`）已經不見了（`lsusb` 裡完全消失），`lsusb` 多了一顆
    CH340（`/dev/ttyUSB0`）——應該是使用者把外接鏡頭換成接上了 ESP32
    開發板。改用這台機器上還在的內建鏡頭（`/dev/video0`，ACER HD User
    Facing）測試這次的自動控制功能，跟 camera_ball 之前的色相/面積測試一
    樣，選哪顆鏡頭不影響這次改動的邏輯本身（控制項存不存在是鏡頭/驅動的
    事，不是程式邏輯的事）。
  - `tracker.py` 的 `BallTracker` 新增建構子參數
    `disable_autofocus`/`focus`/`disable_auto_exposure`/`exposure`/
    `disable_auto_wb`（前三個預設 `True`，即預設關閉），新增
    `_apply_manual_controls()`，在 `open()` 成功後呼叫。每個控制項都是
    「`set()` 失敗只印警告、不當成致命錯誤」，因為不是每顆鏡頭都支援（例如
    固定焦距的鏡頭本來就沒有自動對焦可關）。`__main__.py` 新增對應的
    `--keep-autofocus`/`--keep-auto-exposure`/`--keep-auto-wb`（保留自動，
    預設不加才是關閉）與 `--focus`/`--exposure`（手動值，鏡頭/驅動相關、
    沒有通用單位，需要自行試）。
  - **實測釐清 V4L2 的 auto exposure 語意**（這是這次最容易做錯的地方）：
    UVC/V4L2 的慣例是整數 `1`=手動、`3`=光圈優先（自動），但 OpenCV 在
    DirectShow（Windows）或舊版某些 backend 上，歷史上把這個控制映射成浮
    點數 `0.25`（手動）/`0.75`（自動）。查文件/網路上两種說法都有、互相矛
    盾，所以沒用猜的，直接在這台機器上實測：讀到鏡頭目前值是 `3.0`，
    `cap.set(CAP_PROP_AUTO_EXPOSURE, 1)` 成功、讀回 `1.0`；之後
    `cap.set(..., 0.25)` 回傳 `False`（已經是手動模式，這個浮點值在這個
    backend 上不被接受）。確認這台機器用的 OpenCV 5.1.0 V4L2 backend 走的
    是整數慣例。`_apply_manual_controls()` 的寫法是兩種都試（先試 `1`，失
    敗才試 `0.25`），不只是因為實測結果，也因為沒辦法窮舉所有鏡頭/驅動/
    OpenCV 版本組合，讓程式碼本身兼顧兩種慣例比只信任這次量到的結果更穩。
  - 驗證：`ruff format`/`ruff check`/`mypy` 全部通過（7 個檔案）。用這台
    機器上 `/dev/video0` 的實體鏡頭實測（鏡頭測試完已手動復原成自動模式，
    不影響使用者原本的視訊通話等用途）：(a) 預設（三個 disable 都
    `True`）開啟後讀回 `AUTO_EXPOSURE=1.0`、`AUTO_WB=0.0`（兩者都確實被設
    成手動）、`AUTOFOCUS` 設定失敗並正確印出警告（這顆鏡頭沒有這個控制
    項，固定焦距）；(b) 個別測試 `disable_auto_exposure=False`/
    `disable_auto_wb=False` 時，鏡頭原本的自動值（`3.0`/`1.0`）完全不會
    被改動——第一次測試時忘記在兩次開關之間把鏡頭復原成自動模式，一度誤以
    為「keep-auto 沒作用」，後來手動把鏡頭設回 auto 再重新開一次
    `BallTracker` 確認問題出在測試腳本（鏡頭的控制項設定值會跨
    `VideoCapture` 的開關持續存在，是硬體/驅動層級的狀態，不是
    `BallTracker` 沒清乾淨），不是程式邏輯錯誤。
- 2026-12-09（接續）：把 `camera_ball` 整合進 `heatmap.py`（單一指令同時啟動
  鏡頭追蹤與 GUI 監控），軌跡隨時間渲染在預覽畫面上，並修掉一個讓這次整合
  測試完全卡住的既有問題（VL53L7CX 不存在時開機無限迴圈）。三件事都是使用
  者在同一次對話裡提出的需求/發現，放在一起記錄。
  - **架構決定（先問過使用者）**：`heatmap.py` 跟 `camera_ball` 不能同時
    各開一條序列埠連線，所以「整合成同一指令」選擇合併成同一個 Python 行
    程，而不是另外寫 launcher 同時起兩個行程——後者仍然要處理序列埠共享，
    等於沒解決問題，只是換了個地方卡住。
  - 新增 `script/camera_ball/viz.py`：`Trail` 類別記錄最近 N 秒的偵測像素
    位置，`draw()` 畫成漸層軌跡（舊藍新綠），同時疊在 raw/mask/annotated
    三個預覽視窗——這是對使用者原問題「追蹤目標點能不能隨時間渲染在二值化
    /原始影像上」的回答：答案是軌跡（trail），不是只在當下一幀畫一個點。
    `__main__.py` 原本各自實作的 `_draw_annotated()` 改成呼叫 `viz` 共用，
    新增 `--trail-seconds`（預設 2 秒，0 關閉）。
  - 新增 `script/camera_ball/worker.py`：`CameraWorker` 是背景執行緒版的追
    蹤迴圈，**刻意不開序列埠**，只把偵測結果（含是否完成顏色/位置校正）寫
    進執行緒安全的 `CameraState`，由呼叫端（`heatmap.py`）決定要不要送指
    令。除錯時發現一個執行緒安全問題：`cv2.destroyWindow()` 一開始放在
    `stop()`（呼叫端執行緒）裡，但視窗是在 `CameraWorker` 自己的背景執行
    緒用 `cv2.imshow()` 建立的，cv2 的 Qt backend 不是執行緒安全的視窗物
    件，跨執行緒呼叫 `destroyWindow()` 會印 `QObject::killTimer: Timers
    cannot be stopped from another thread` 警告；改成把視窗清理移進
    `_run()` 自己的 `finally` 區塊（跟建立視窗同一個執行緒），警告仍然在
    行程結束時出現，判斷是 Qt 全域狀態在直譯器關閉時的清理時機問題（跟視
    窗銷毀順序無關），實測不影響功能（程式正常跑完、退出碼 0），記錄下來
    當已知的 cosmetic 限制。
  - `heatmap.py` 新增 `--camera <裝置>`：`App` 新增 `camera`/`camera_active`
    （`C` 鍵切換，送 `i cam`/`i ir`）/`camera_min_interval`，新增
    `poll_camera()` 在每幀節流把 `CameraWorker.snapshot()` 的結果送給韌體。
    發現送出頻率（預設 30Hz）跟其他指令（使用者操作觸發、很少）量級差三個
    數量級以上，若沿用 `SerialLink.send()`（每次都寫一行進訊息紀錄）畫面
    會被洗版，所以新增 `send_quiet()`（`SerialLink`/`DemoLink` 都加，給
    `DemoLink` 加時把原本 `send()` 開頭就寫 log 的邏輯拆成 `_process()` +
    外層的 log，`send()`/`send_quiet()` 共用 `_process()`）。`main()` 延遲
    `import camera_ball.*`（只在 `--camera` 有值時才 import），沒用這個功
    能的人不會被迫裝 opencv。
    - **抓到一個 bug（送出前的 review 發現，未上線）**：`if not
      camera_worker.tracker.hue:` 用真假值判斷「顏色是否已設定」，但
      `hue=0` 是合法色相（偏紅），`not 0` 為真，會誤判成「尚未設定顏色」
      而印警告。改成 `is None` 判斷。這提醒之後任何「用 0 當合法值的可選
      參數」都要留意同樣的陷阱。
  - **實機驗證過程中發現的既有問題**：這次首次用這台 dev 機器同時接上
    ESP32（CH340，`/dev/ttyUSB0`）與鏡頭（Microdia，`/dev/video2`）做真正
    的端對端測試，但序列埠完全沒有任何輸出（`?`／STAT 都收不到）。排查過
    程：先懷疑 DTR/RTS 重置時序（之前的記錄也遇過類似問題），用
    `esptool.py ... chip_id` 確認韌體本身沒問題、也能正常重置；用
    `pyserial` 手動脈衝 RTS（`rts=True→False→True`，結束於 `rts=True`）結
    果還是沒輸出——後來意識到這組脈衝結束在 `rts=True`，如果這個電路是
    `RTS=True → EN 低電位（重置）` 的映射，等於讓板子停在重置狀態；改成
    結束於 `rts=False`（先 `dtr=False` 再開埠避免 open 本身造成的 glitch，
    然後 `rts=True→False`）後，開機訊息正常出現：
    `初始化 VL53L7CX 韌體中...` → `在 SDA=GPIO22 / SCL=GPIO21 找不到 I2C
    裝置 0x29` → `請檢查電源與接線 (status=2)`，之後就沒有任何輸出了——
    印證了 `IRSensorArray::halt()`（2026-10-22 就記錄過的已知問題：「開機
    卡死，需靠接線檢查」）的影響範圍比原本以為的更嚴重：不只是「開機卡
    死」，是**整條 `setup()` 永遠走不到 `loop()`，序列埠從此什麼指令都不
    會回應**，包含這次新增的 `i`/`e` 指令——這代表沒接 ToF 感測器時韌體端
    的 `BallSource`/鏡頭功能完全沒有切入點可以測試，但使用者這次明確表示
    不想重新接上 ToF（只想用鏡頭）。
  - **修正**：使用者的指示是「不要移除邏輯、找不到時忽略或轉成偵測鏡
    頭」，所以把 `halt()`（印訊息後 `while(1)` 卡住）改成 `fail()`（印訊
    息後回傳 `false`，不卡住）；`IRSensorArray::begin()` 回傳型別從 `void`
    改成 `bool`，新增 `ready` 成員，`changeResolution()`/`readData()` 在
    `!ready` 時是安全的 no-op（不會去碰還沒初始化成功的 `sensor` 物件）；
    `main.cpp` 新增 `tofReady`，`setup()` 抓到 `irSensor.begin()` 回傳
    false 時印警告並**自動把 `ballSource` 設成鏡頭**（對應使用者說的「轉
    成偵測鏡頭」）——IR 來源在沒有感測器時只會永遠回報「球不在」，沒有理
    由還留在那個來源；`printStatus()`（`s` 指令）新增一行 ToF 連線狀態，
    跟既有的伺服驅動狀態同樣風格。改的過程中發現一個命名陷阱：
    `readData()` 裡原本有個同名的區域變數
    `uint8_t ready`（VL53L7CX 的「這一幀資料準備好了嗎」，跟新增的成員
    `ready`（感測器整體是否初始化成功）完全是兩回事），會互相遮蔽，改名成
    `dataReady` 才消除混淆，而不是直接讓新成員跟舊的區域變數同名。
  - 驗證：`pio run -e esp32` 無警告；`ruff format`/`ruff check`/`mypy`
    全部通過（9 個檔案）；`clang-format -i -style=file` 排版過
    `main.cpp`/`IRSensorArray.h`/`.cpp`。**這次把修正過的韌體實際燒進這台
    ESP32**（`pio run -e esp32 -t upload --upload-port /dev/ttyUSB0`），用
    這台機器上真正的鏡頭（`/dev/video2`）與真正的開發板做了完整的端對端
    測試（不是 mock，不是 `--demo`）：
    1. 板子在沒有 ToF 感測器的情況下正常開機，持續輸出 STAT（確認卡死問
       題解除），STAT 的 `ballSource` 欄位開機就是 `1`（確認自動切到鏡
       頭）。
    2. 用 `heatmap.py` 的真正 `SerialLink` 連上這塊板子、真正的
       `CameraWorker` 開這顆鏡頭，模擬按下 `C` 鍵：韌體 STAT 回報
       `ball_source=1`、`present=0`（鏡頭目前視野內沒有符合設定色相的物
       體，正確送出 `e none`）；再按一次 `C`：韌體 STAT 回報
       `ball_source=0`，確認切回紅外線來源。
    3. `viz.Trail` 的軌跡渲染用合成的移動球位置驗證（這台機器上的鏡頭當
       下對著過曝的白牆，沒有合適的真實移動目標可以直接用鏡頭驗證軌跡視
       覺效果），確認 raw/mask/annotated 三個畫面都正確疊上舊藍到新綠的
       漸層軌跡線段。
    4. `--demo --camera` 組合（真鏡頭 + 模擬韌體）另外驗證過一輪，確認
       `DemoLink` 的 `send_quiet()`/`ball_source` 模擬與真實 `SerialLink`
       路徑行為一致。
  - **尚待確認**：這次修正後的韌體（含 `BallSource`/`tofReady`/ToF 卡死修
    正）已經是目前燒在這塊 ESP32 上、也是這次 commit 會收錄的版本，但
    **真正接上 VL53L7CX 之後**（ToF 感測器仍在、只是這次測試時沒接著）的
    行為尚未在本次重新驗證（原本的 ToF 功能、4x4/8x8 偵測等邏輯完全沒有
    被這次改動碰到，理論上不受影響，但這台板子這次全程沒接 ToF，無法在
    這個環境裡實測確認）；`CameraWorker` 的顏色/位置校正也還沒真的用一顆
    有特定顏色的球做過（這台機器附近沒有適合的固定顏色球），色相/飽和度
    /明度門檻的實際效果仍待使用者在真實平台場景下用 `--pick-color` 調整。
- 2026-12-09（接續）：排查「好像會一直開啟 pygame 視窗」、把自動曝光改成
  預設保留，並整理「單一指令同時看 heatmap + 原始畫面 + 二值化畫面」的步
  驟——三件事都是使用者在同一則訊息裡提出的。
  - **排查「一直開啟 pygame 視窗」**：懷疑是視窗重複建立或行程崩潰重啟的
    迴圈，沒有用猜的，直接在這台機器上背景執行
    `python heatmap.py --camera /dev/video2`，用 `xwininfo -root -tree`
    （標準 X11 工具）列出目前所有視窗，3 秒後跟 7 秒後各看一次：兩次都穩
    定是剛好 4 個視窗——`平衡球平台監控`（heatmap 的 pygame/OpenGL 主視
    窗）、`camera_ball raw`/`mask`/`annotated`（`CameraWorker` 開的三個 cv2
    預覽視窗），沒有重複、沒有崩潰重開的跡象。**結論：這不是 bug，是
    `--camera` 的預期行為**——一個指令會同時開 4 個視窗（1 個 GUI + 3 個
    鏡頭預覽），只是使用者原本預期只會看到 heatmap 的 GUI 視窗，沒想到
    `--camera` 會額外多開 3 個，所以感覺上「突然多了好幾個視窗」像是哪裡
    出錯；其實這正好是使用者後面問的「能一起開啟 heatmap、原始影像、二值
    化影像的步驟」要的效果，兩個問題答案是同一件事。想只看 GUI 不看鏡頭預
    覽的話可以加 `--camera-no-preview`。
  - **自動曝光預設改成保留**：使用者的條件式需求「如果自動曝光不影響彩度
    則預設啟用」，所以先做實測而不是直接改——在這台機器上對同一顆鏡頭分別
    用自動曝光（`CAP_PROP_AUTO_EXPOSURE=3`）與手動曝光（`=1` 搭配
    `CAP_PROP_EXPOSURE=150`，這個值是之前在另一顆鏡頭上測出來的，這次刻意
    沿用來看「隨便塞一個手動值」的後果）各連續讀 60 幀、取畫面中央
    80x80 patch 的 HSV 平均值：自動曝光下色相 mean=78.08° std=0.83°（幾乎
    不動），明度 std=10.6（有正常的自動調整浮動，但不影響色相）；手動曝光
    150 下畫面整個過曝死白，色相/飽和度/明度變成 0/0/255（完全不能用）。
    結論完全支持使用者的假設方向：自動曝光對色相的影響遠小於「隨便指定一
    個沒驗證過的手動值」造成的風險，所以**把預設從關閉改成保留自動曝光**。
    對焦/白平衡的預設維持不動（使用者只問了曝光，這兩個也還沒有類似的實測
    支持改變預設）。
    - `tracker.py`：`BallTracker.__init__` 的 `disable_auto_exposure` 預設
      值從 `True` 改成 `False`；`worker.py` 的 `CameraWorker` 同步。
    - `__main__.py` 的 CLI 原本是 `--keep-auto-exposure`（預設關閉、加這個
      旗標才保留），語意已經反過來，改成 `--disable-auto-exposure`（預設
      保留、加這個旗標才關閉），新增 `--exposure` 的說明提醒「需搭配
      `--disable-auto-exposure`、沒有通用值、請先看預覽視窗確認沒有過曝/
      欠曝」。`heatmap.py` 的 `--camera-keep-auto-exposure` 同步改成
      `--camera-disable-auto-exposure`，並補上原本沒有串進去的
      `--camera-exposure`（`CameraWorker`/`BallTracker` 的 `exposure` 參數
      本來就有，只是 `heatmap.py` 的 CLI 之前沒有對應選項可以設定）。
    - **這是會讓既有使用者命令稿「失效」的改動**：任何人原本打算用
      `--keep-auto-exposure`（即使從沒真的下過，只是看過 `--help`）都要改
      成 `--disable-auto-exposure`，而且意思完全相反（舊的是「保留自動」
      旗標，新的是「關閉自動」旗標）。因為這兩個指令都還沒正式交付使用、
      這次 commit 之前也沒有人在用，所以直接改名而不是保留舊旗標當別名。
  - 驗證：`ruff format`/`ruff check`/`mypy` 全部通過（9 個檔案）。用這台機
    器上真正的 `/dev/video2` 開 `BallTracker`（預設參數）確認
    `CAP_PROP_AUTO_EXPOSURE` 讀回 `3.0`（維持自動，不像修正前會被設成
    `1.0`）、`CAP_PROP_AUTOFOCUS`/`CAP_PROP_AUTO_WB` 的行為不受影響（跟修
    正前一樣，對焦印警告、白平衡成功關閉）。`heatmap.py --camera` 的 4 視
    窗現象用 `xwininfo` 驗證過，見上一段。
- 2026-12-09（接續）：新增 `depth_calibration.py`，用球的視覺大小（直徑）推
  算深度，取代多點位置校正——起因是使用者問「有辦法不位置校正嗎，靠真實球
  的大小和影像中的球大小推算高度」，先解釋這類方法最少仍需要 1 個參考點
  （鏡頭焦距必須從某處推出來），使用者確認後選擇做這個簡化版，並澄清真正
  的動機不是嫌 4~8 點太多，而是「平台位置不好實際量測」——這點對設計方向很
  重要：這個方法真正解決的是「只需要一個最容易確定的點（平台中心）、量一條
  垂直距離（用捲尺量鏡頭到球的距離，不是在圓形平台上標定精確 x/y 座標）」，
  不是單純「點數變少」。
  - 原理（針孔相機相似三角形）：`focal_px = 已知距離下量到的直徑(px) *
    已知距離(mm) / 真實直徑(mm)`，之後 `深度(mm) = focal_px * 真實直徑(mm) /
    目前直徑(px)`，`平台座標 = (目前像素位置 − 校正時的像素原點) * 深度 /
    focal_px`。跟 `calibration.py` 的多點 homography 比，代價是精確度——
    homography 完全不管鏡頭角度/畸變，這個方法**假設鏡頭垂直架在平台正上
    方**，角度沒對準、或球偵測到的輪廓大小有雜訊都會直接變成深度誤差（連
    帶讓 x/y 也錯，因為兩者共用同一個深度值）。
  - 為了讓兩種校正方式能被上層程式碼一致呼叫，把 `calibration.Calibration.
    to_platform_mm()` 的參數從裸的 `(px, py)` 改成吃一個 `Detection`（只用
    `det.px`/`det.py`，忽略 `det.radius`），`DepthCalibration.to_platform_mm
    (det)` 則三個欄位都要用（`det.radius*2` 換算直徑）——這樣
    `__main__.py`/`worker.py` 的呼叫端可以統一寫
    `calib.to_platform_mm(det)`，不必判斷現在是哪一種校正物件。新增型別別名
    `CalibrationLike = Calibration | DepthCalibration` 方便標註。
  - `__main__.py` 新增 `--calibration-method {points,depth}`（預設
    `points`，不改變既有行為）、`--depth-calibration`（校正檔路徑）、
    `--ball-diameter-mm`（預設 40mm 標準乒乓球）、`--depth-rotation-deg`/
    `--depth-flip-x`/`--depth-flip-y`（x/y 方向跟平台不符時的事後修正，見
    `depth_calibration.py` 的說明）、新增 `run_depth_calibration()`：互動
    流程是先 `input()` 問鏡頭到球（平台中心）的垂直距離，再進預覽迴圈等待
    使用者把球放到中心、按 SPACE 記錄當下的像素位置與視覺直徑算出焦距。
    `worker.py`（`heatmap.py --camera` 整合用）同步新增
    `calibration_method`/`depth_calibration_path` 參數；`heatmap.py` 新增
    `--camera-calibration-method`/`--camera-calibration`（改成只對應多點校
    正）/`--camera-depth-calibration`，未校正時的警告訊息會依照目前選的
    method 印出對應的校正指令。
  - 驗證：`ruff format`/`ruff check`/`mypy` 全部通過（10 個檔案）。合成測
    試（假設已知相機焦距 1000px、球直徑 40mm，模擬 4 組不同 x/y/深度的偵測
    結果，`from_reference()` 反推焦距誤差 <1e-6，`to_platform_mm()` 換算回
    原始 x/y 誤差 <1e-3mm；`flip_x`+`rotation_deg=90` 的座標轉換驗證正確；
    存檔/讀檔 round-trip、未校正時丟 `RuntimeError`、直徑/距離 <=0 丟
    `ValueError` 都個別驗證過）。**實機部分**：這次鏡頭在測試過程中又被拔
    掉又插回（第三次了，這次是因為使用者同時在量測/操作實體裝置），用這台
    機器上真正的 `/dev/video2`（鏡頭重新插上後）與內建鏡頭 `/dev/video0`
    （鏡頭拔掉時的備援）跑過 `run_depth_calibration()` 的互動流程（輸入
    距離 300mm 後正確進入預覽迴圈等待 SPACE），以及 `heatmap.py --camera
    --camera-calibration-method depth` 整合路徑，兩者都無例外、警告訊息正
    確顯示對應的校正指令。**沒有實際用已知直徑的球、已知距離完成一次真正
    的深度校正**（這台機器附近沒有可靠量到距離的球跟捲尺），所以 1 點校正
    後的實際換算準確度、x/y 方向是否符合平台慣例，都還沒有實機數據，需要
    使用者在真實平台上用 `--calibrate --calibration-method depth` 跑一次
    並移動球確認方向。
- 2026-12-09（接續）：使用者在真實平台上完成了深度校正（`depth_calibration.
  json` 真的有數值了）並回報「有球位置了，馬達也能動，為什麼平台無法自動平
  衡」，兩輪即時診斷 + 一個功能需求，記錄如下。
  - **診斷 1：為什麼按了 R 之前都不會動**——在使用者的 `heatmap.py --camera`
    行程還沒啟動的空檔，直接連上 `/dev/ttyUSB0` 送 `s` 指令讀目前狀態，發現
    `模式: 指定傾角`（`MODE_TILT`）——開機預設就是這個模式（`Config.h` 的
    `AUTO_BALANCE_AT_BOOT=false`），而 `loop()` 的 PID 區塊開頭就是
    `if (mode != MODE_BALL && mode != MODE_ORBIT) return;`，不管球位置或馬
    達好不好用，不在這兩個模式就整段跳過。這不是這次改動造成的問題，是
    一直都存在的既有設計（CLAUDE.md 很早就記過「開機後維持水平、不自動平衡」
    這件事），只是使用者這次才第一次被這個狀態卡住。解法是按 R（或送 `r`
    指令）進入 `MODE_BALL`。
  - **診斷 2：按了 R、來源也切鏡頭了，為什麼還是「無球」**——使用者確認
    模式/來源都對了，但「偵測」顯示無球。這次沒有連序列埠（`heatmap.py` 正
    在跑，不搶它的埠），改用 `xwininfo`/`mss` 截圖看鏡頭的 `annotated` 視
    窗，確認球有被穩定偵測到（綠圈+紅點），所以問題不在色相/二值化。直接去
    看 `script/camera_ball/` 目錄下的校正檔：`depth_calibration.json` 存
    在且有真實數值，但 `calibration.json`（多點校正）不存在；而當時執行的
    指令是 `heatmap.py --camera /dev/video2`，**沒有加
    `--camera-calibration-method depth`**，預設值 `points` 對應的校正檔
    不存在，所以 `CameraWorker.calib.calibrated` 為 False，偵測到球也不會
    算出平台座標，一路送 `e none`。解法是重開
    `heatmap.py --camera /dev/video2 --camera-calibration-method depth`。
    這兩輪診斷都是直接讀系統當下的實際狀態（序列埠 STAT、磁碟上的校正檔、
    即時螢幕截圖）找到的，沒有用猜的。
  - **新功能**：使用者接著問「讓 q 模式可以使用相機座標發送指令」，追問後
    確認只是要確認/測試（q 模式的球位置來源跟 MODE_BALL 共用
    `loop()` 裡同一段 `present`/`px`/`py` 計算，程式碼本身不分來源，理論上
    已經能用鏡頭座標跑；沒有因此另外改韌體），真正要做的是「渲染目標點
    （自動平衡的定點、繞圈隨時移動的點）在 annotated 畫面」。
    - 新增 `Calibration.to_pixel(x_mm, y_mm)` 與
      `DepthCalibration.to_pixel(x_mm, y_mm)`——`to_platform_mm()` 的反方
      向，專門給「理論座標」（PID 目標、繞圈瞬時目標，不是偵測到的球）換
      算回像素位置。`DepthCalibration` 沒辦法像偵測球那樣用視覺直徑反推深
      度（目標點不是真的物體，沒有直徑），改用校正當下記錄的那個距離
      （新增 `reference_distance_mm` 欄位）當深度基準，假設目標點跟校正
      用的球一樣躺在平台表面；這個欄位是這次才加的，**使用者已經做好的那
      份 `depth_calibration.json` 沒有這個值**，`to_pixel()` 會丟例外要求
      重新校正（`to_platform_mm()`，也就是球偵測本身的換算，不受影響，不
      需要重新校正）。
    - `viz.py` 新增 `draw_target()`（跟 heatmap.py 的 `TARGET_COLOR` 同一
      個顏色，鏡頭視窗跟 ToF 熱圖的目標十字看起來一致）。`worker.py` 的
      `CameraWorker` 新增 `set_target()`（執行緒安全設定/清除目標點）；
      `heatmap.py` 的 `App` 新增 `update_camera_target()`（`poll_camera()`
      每幀呼叫），邏輯整段從 `center()` 畫 ToF 熱圖目標十字那段複製過來
      （`mode==0` 固定目標、`mode==5` 用 STAT 的 `orbit_angle`/
      `orbit_settling` 算瞬時目標、其他模式清成 `None`），只是不必換算成
      格點座標。刻意不綁 `camera_active`——目標點跟目前實際驅動 PID 的來
      源無關，即使來源是 IR，鏡頭預覽照樣能疊出來對照。
    - 驗證：`ruff format`/`ruff check`/`mypy` 全部通過（10 個檔案）。合成
      數學測試：`Calibration.to_pixel` 對 5 個校正點反推誤差 0（homography
      互逆理論上就該精確）；`DepthCalibration.to_pixel`/`to_platform_mm`
      在 4 組旋轉/翻轉組合（含同時翻轉+旋轉）下 round-trip 誤差 <1e-6；
      舊校正檔缺 `reference_distance_mm` 時 `to_pixel()` 正確丟出
      `RuntimeError`，`to_platform_mm()` 不受影響。**實機部分**：直接用
      這台機器上 `/dev/video2` 對著真實平台（球是橘色乒乓球，跟使用者現場
      校正用的是同一顆）拍一幀真實畫面，合成一個校正、呼叫 `to_pixel()`
      疊上目標十字，截圖確認球的偵測圈（綠）、目標十字（洋紅）正確分開顯
      示在同一張真實畫面上（不是純數學驗證，是真的鏡頭幀）；另外用
      `DemoLink` + `App` + 真實 `CameraWorker` 跑過完整整合（送 `r`/`g`/
      `q`/`l` 指令），確認 `update_camera_target()` 在 `MODE_BALL` 回傳固
      定目標、`MODE_ORBIT` 回傳隨時間變化的瞬時目標、切回 `MODE_TILT` 後正
      確清成 `None`。**沒有在使用者的真實平台上實際看過 annotated 視窗裡
      目標十字跟著繞圈球移動**（這次驗證分成「真實畫面疊圖」與「目標點計
      算邏輯」兩段，沒有同時具備真實平台+即時韌體連線的整合測試環境），上
      機後請用 `q` 指令實際觀察十字會不會正確跟著移動。
- 2026-12-09（接續）：使用者依指示手動在 `depth_calibration.json` 加上
  `reference_distance_mm` 後回報「球位置甚至無法傳到 ESP32」且
  「annotated 顯示？？？？？」，抓到兩個問題：一個是真的 bug（中文字型），
  一個是同一種校正方式沒對上的狀況第三次發生（分別記在上面兩則：一次是
  `heatmap.py --camera` 忘記加 `--camera-calibration-method depth`、現在
  這次原因相同），這次直接把這個易踩的坑修掉而不是再提醒一次。
  - **bug：cv2.putText() 不支援中文**，畫出來的中文字元全部變問號——用
    `cv2.putText(img, "偵測到球但未校正位置", ...)` 實際畫一張圖驗證過，
    確認是 OpenCV 內建 Hershey 字型的限制（不是這次新增的 target 渲染功能
    造成的，是 `worker.py`/`__main__.py` 原本疊字說明用的中文字串本來就有
    這個問題，只是先前沒有人在「偵測到球但未校正位置」這個分支卡住過，所
    以沒被注意到）。把 `worker.py`/`__main__.py` 裡所有會疊在預覽視窗上的
    文字（`cv2.putText` 的輸入）全部換成英文；終端機的 `print()` 不受這個
    限制，中文說明維持不變。
  - **用使用者實際的校正檔＋真實鏡頭直接重現並排除**：先懷疑是
    `reference_distance_mm` 本身的問題，直接呼叫
    `DepthCalibration.to_platform_mm()`（球偵測本身的路徑，不是這次新增的
    `to_pixel()`）測試，`calibrated=True`、換算結果正常，排除這個欄位的嫌
    疑；再用完整的 `CameraWorker`（`calibration_method="depth"`）對著真實
    鏡頭連續讀 10 次，`present=True` 穩定、`x_mm/y_mm` 數值合理——確認這個
    欄位沒有造成任何計算上的問題。「annotated 顯示？？？？？」只會在
    `det.present and not calibrated` 這個分支出現，代表使用者的即時執行環
    境裡 `calibrated` 其實是 False，印證了「校正方式沒對上」的推測（多半
    又是用預設的 points 方式，沒有被實際存在的 depth 校正檔對上）。
  - **修正（這次的實際改動，不只是請使用者小心）**：`camera_ball/
    __main__.py` 的 `--calibration-method` 與 `heatmap.py` 的
    `--camera-calibration-method` 預設值都改成 `None`；兩邊的 `main()` 在
    使用者沒有明確指定時，依磁碟上實際存在哪個校正檔自動判斷——**只有**
    depth 校正檔存在、points 校正檔不存在時才自動選 depth，其餘情況（兩者
    都有/都沒有）維持原本的 points 預設，不去猜使用者比較想用哪一種；自動
    選擇時會印一行 `>> 未指定 --calibration-method，依現有校正檔自動選
    擇：...` 讓使用者知道發生了什麼，不是靜默切換。這樣「做過 depth 校正、
    忘記加旗標」這個已經發生兩次的失誤情境會自動選對，不需要使用者每次都
    記得這個旗標。
  - 驗證：`ruff format`/`ruff check`/`mypy` 全部通過（10 個檔案）。用
    `cv2.putText` 直接畫中文字串確認變問號（重現問題）；把使用者實際的
    `color.json`/`depth_calibration.json` 複製進來，分別測試
    `python -m camera_ball --dry-run --no-preview`（不加
    `--calibration-method`）與 `heatmap.py --camera`（不加
    `--camera-calibration-method`）：兩邊都印出「自動選擇：depth」，且都
    **沒有**印「尚未做位置校正」的警告——確認自動判斷正確解決了使用者回報
    的情境。測試腳本與複製進去的校正檔測完都清掉了，沒有留在 worktree 裡。
