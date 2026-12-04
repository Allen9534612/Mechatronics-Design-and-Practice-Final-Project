// 全專案共用設定（腳位、感測器、機構尺寸、伺服校正、PID 預設值）。
// 單位：長度 mm、角度 度、週期 ms。球位置以盤面中心為原點。

#pragma once

#include <Arduino.h>

// 主控制迴圈。USE_IR_SENSOR 為 false 時改由序列埠手動輸入球位置。
static constexpr long SERIAL_BAUD = 115200;
static constexpr uint32_t CONTROL_PERIOD_MS = 20;
static constexpr uint32_t STAT_PERIOD_MS = 100;
// DATA（距離矩陣）的最小輸出間隔。球位置估測仍以感測器全速執行，這裡只節流
// 「送給 GUI 畫熱圖」的部分：4x4 60Hz 時一行約 133 bytes、8x8 約 470 bytes，
// 超過 ESP32 的 TX 緩衝區就會阻塞 loop()，實測把控制週期從 20ms 拖到 31ms
// （8x8 更到 64ms）。50ms（20Hz）對人眼看熱圖已經足夠。0 表示每幀都送。
static constexpr uint32_t DATA_PERIOD_MS = 50;
static constexpr bool USE_IR_SENSOR = true;

// 開機後的預設姿態是水平（使用已儲存的原點），不會自動開始平衡；要平衡時
// 輸入 r（或按 GUI 的「自動平衡」）。設為 true 則開機後直接進入自動平衡。
static constexpr bool AUTO_BALANCE_AT_BOOT = false;

// I2C 匯流排：VL53L7CX 使用 Wire，PCA9685 使用獨立的 Wire1，避免伺服的雜訊
// 與傳輸時間影響感測器。
static constexpr uint8_t TOF_I2C_SDA_PIN = 22;
static constexpr uint8_t TOF_I2C_SCL_PIN = 21;
// 每幀要把整個結果緩衝區搬回來，400kHz 下實測 4x4 要 14.4ms、8x8 要 38.4ms，
// 會直接阻塞 loop()（控制週期因此從 20ms 變成 29/65ms）。2026-11-18 用這組接線
// 與拉電阻做過二分搜尋：400k/500k/700k/850k 都能在開機時找到裝置，1MHz 找不到
// （裝置斷線中止，900k~980k 尚未測到）；850k 是目前確認可用的最高值，未重新
// 量過 850k 下實際的讀取耗時，上傳後請先確認開機訊息為「成功找到裝置」。
static constexpr uint32_t TOF_I2C_FREQ_HZ = 850000;
static constexpr uint8_t SERVO_I2C_SDA_PIN = 18;
static constexpr uint8_t SERVO_I2C_SCL_PIN = 19;
static constexpr uint32_t SERVO_I2C_FREQ_HZ = 400000;

// VL53L7CX。TOF_LPN_PIN 沒接線時為 -1；TOF_FOV_DEG 為單邊視角。
static constexpr uint8_t TOF_I2C_ADDRESS = 0x29;
static constexpr int TOF_LPN_PIN = -1;
static constexpr int MAX_GRID_SIZE = 8;
static constexpr int TOF_DEFAULT_GRID_SIZE = 4;
static constexpr uint8_t TOF_FREQ_4X4_HZ = 60;
static constexpr uint8_t TOF_FREQ_8X8_HZ = 15;
static constexpr float TOF_FOV_DEG = 60.0f;

// 銳化會把互相重疊的近距離目標標成狀態碼 12 而被篩選丟棄（透過壓克力板量測
// 時，板子與球靠得很近，預設值會讓大部分區域失效），需設為 0。
static constexpr uint8_t TOF_SHARPENER_PERCENT = 0;

// 區域有效性篩選：距離 (mm) 與 signal_per_spad。透過壓克力板量測時，板子的鏡面
// 反射強度可高達數萬、球約數千，所以強度上限放寬，由估測器處理尖峰；距離下限
// 要低於板子與球的實際距離（約 45 mm）。
// 以下距離上下限是在 PLATFORM_DEFAULT_HEIGHT_MM 這個高度量測校正的；感測器固定
// 在機構上方往下看，平台高度 (height) 數字增加＝平台降低＝感測器到平台的距離
// 變遠，兩者近似 1:1（mm 對 mm），所以實際門檻會依目前高度與這個基準高度的差
// 距平移，見 IRSensorArray::setHeight()。
static constexpr int TOF_FILTER_MIN_DISTANCE = 10;
static constexpr int TOF_FILTER_MAX_DISTANCE = 500;
static constexpr int TOF_FILTER_MIN_STRENGTH = 1;
static constexpr int TOF_FILTER_MAX_STRENGTH = 1000000;

// 球偵測（BallPositionEstimator）：強度取 log10(signal_per_spad)，
// 8x8 與 4x4 各一組，可分開調整。
// SPIKE_JUMP：比鄰居中位數高這麼多的單點，視為板子的鏡面尖峰。
// RISE：區塊門檻 = 背景 + RISE，背景取最低 1/8 的強度。
// MIN_PEAK：區塊門檻的下限，空板子的非尖峰區域都低於它。
// MIN_ZONES：最大區塊至少要幾個區域才算有球。
// 皆以空板子（水平與 ±10° 傾斜）與球在中心的實測驗證。4x4 空板子去除尖峰後
// 最強為 10^2.54，球為 10^2.88 以上，所以 4x4 的 MIN_PEAK 取 2.7。
static constexpr float BALL_SPIKE_JUMP_LOG10_8X8 = 1.0f;
static constexpr float BALL_RISE_LOG10_8X8 = 0.6f;
static constexpr float BALL_MIN_PEAK_LOG10_8X8 = 2.9f;
static constexpr int BALL_MIN_ZONES_8X8 = 3;
// 2026-12-02：球在正中心時量到中間 2x2 強度 2.70~3.44、背景只有 0.3~2.1，
// 最亮的那一格跟 8 鄰居中位數差到 1.49，超過原本的 1.0，被當成鏡面尖峰整
// 格濾掉，導致偵測斷斷續續（濾掉最亮點後，剩下的有時候過 MIN_PEAK、有時
// 候不過）。調鬆到 2.0，給球的訊號留餘裕；文件記錄的鏡面尖峰差距通常是
// 2 個數量級以上（10^4~10^5 對 10^2~10^3），2.0 仍然遠低於真正的鏡面尖峰。
static constexpr float BALL_SPIKE_JUMP_LOG10_4X4 = 2.0f;
// RISE/MIN_PEAK 調高是另一次修正：球停在格點邊界附近時，重心估計會在兩個
// 鄰近離散值間跳動，提高門檻減少邊界雜訊像素被算進重心（見 main.cpp 的
// BALL_POSITION_ALPHA 說明）。跟上面的 SPIKE_JUMP 是兩個獨立問題的修正。
static constexpr float BALL_RISE_LOG10_4X4 = 0.4f;
static constexpr float BALL_MIN_PEAK_LOG10_4X4 = 2.6f;
static constexpr int BALL_MIN_ZONES_4X4 = 2;

// 次格點內插的軟性權重地板：位置重心除了區塊本身（過門檻、連通）的格子，
// 也把外圍一圈鄰居納入，權重 = max(0, 強度 - (門檻 - 這個值))——只有
// 「接近門檻」的鄰居格會貢獻權重，用意是即使區塊只有 1 格過門檻（重心公式
// 退化成整數座標），鄰居格的次門檻訊號也能把重心內插到真實位置，同時避免
// 把離門檻很遠的背景雜訊也算進去。刻意用一個跟 RISE 無關、較小的固定值，
// 不直接用 thr-RISE 當地板：RISE/MIN_PEAK 哪個決定 thr 會影響 thr-RISE
// 退化成多低（如果 base+RISE 决定 thr，thr-RISE 會变回 base 本身，等於
// 把大半個背景都算進來），這個邊界 case 還沒驗證過，先用固定值比較保守。
// 2026-12-03 實測這片板子的 thr 100% 是 MIN_PEAK 決定（base+RISE 從來沒
// 超過 MIN_PEAK 過），所以目前這個值主要受 MIN_PEAK 影響；是保守起始猜測，
// 需要上機驗證「鄰居雜訊會不會被誤算進重心」。
static constexpr float BALL_CENTROID_SOFT_MARGIN_LOG10 = 0.3f;

// 球位置輸出的指數平滑（main.cpp 的 irBall.x/y，套在 BallPositionEstimator
// 算完之後，不影響估測器本身）。2026-12-02：實測球停在某些位置時，重心估計
// 不是連續小雜訊，是在兩個格點邊界相鄰的離散值之間來回跳（例如 x 在 -32.3
// 跟 -28.5 兩群切換，validZones 穩定在 14~16、沒有跟著切換），提高強度門檻
// 對這種「兩態跳動」沒用，用濾波把它平均掉才對。1.0 = 不濾波（沿用原行為）；
// 沒偵測到球時濾波器重置，球再出現時不會把消失期間的位移當成瞬間移動。
// 0.3 時實測另一個位置幾乎每一幀都在兩群間切換（間距僅約 0.6~1mm，遠低於
// 下面的單幀突波門檻，不會被那層擋到），對這種規律性振盪削弱得不夠——
// 穩態殘餘擺動幅度 ≈ 原始幅度 * α/(2-α)，0.3 時約剩 17.6%，0.1 時約剩
// 5.3%，所以調低到 0.1 換取更多削弱，代價是跟著真實移動的反應變慢。
// 2026-12-02（調回）：0.1 的時間常數約 CONTROL_PERIOD_MS/α=200ms，餵進自動
// 平衡的 PID 後，球一開始偏離中心 26mm，不到 1 秒就衝到 +34mm 飛出視野，
// 懷疑延遲本身加重了過衝。真正的噪訊根因（BALL_SPIKE_JUMP_LOG10_4X4）已經
// 修好，不需要靠重濾波壓噪訊了，調回 0.5（約 40ms 時間常數），兼顧延遲與
// 殘餘雜訊。
static constexpr float BALL_POSITION_ALPHA = 0.5f;

// 單幀突波濾除：跟上一次濾波後的位置比，單幀跳超過這個距離 (mm) 就整幀丟
// 棄（保留上一次濾波值，不進入下面的指數平滑），下一幀若還是跳這麼遠才會
// 真的被採用（代表球真的移動，不是單幀異常）。跟指數平滑是互補的兩層：
// 這層專門擋真正的單幀異常（例如實測過一次單幀跳到 32mm、其他都在
// 22~24mm），指數平滑只能削弱大跳動、沒辦法完全擋掉；這層對延遲幾乎沒有
// 影響（絕大多數幀沒有觸發，只有真的異常的那一幀被丟棄）。20mm 大於目前
// 量到的格點邊界兩態跳動（約 3.7mm），不會誤擋正常的雙態雜訊，交給指數平
// 滑處理；也大於 CONTROL_PERIOD_MS (20ms) 內合理的球移動距離（按目前測過
// 的繞圈速度換算遠低於這個值）。
static constexpr float BALL_MAX_JUMP_MM = 20.0f;

// 漏幀容忍（coasting）：球在平台邊緣時，估測器常常因為連通區塊只有 1 格、
// 不滿足 BALL_MIN_ZONES 而偶爾漏判一幀（2026-12-03 實機量測：自動平衡時
// 約 6~11% 的幀會這樣），但下一幀通常馬上又偵測到。原本漏判的那一幀會讓
// irBall.present 立刻變 false，BalanceController 把它當「球真的不在」，
// 重置積分、微分歸零，球重新出現後微分要從 0 重新建立——頻繁的瞬間重置
// 疑似是「球在邊緣時感覺在跳動」的主因之一。連續漏判在這個幀數以內時，
// 維持上一個已知位置與 present=true（不是真的偵測到新位置，只是不要立刻
// 當作球消失）；超過才真的衰減。2026-10-23 實機量測空板鏡面殘留偶爾也會
// 通過偵測（見 BallPositionEstimator 相關記錄），所以這裡刻意只填補「原本
// 穩定追蹤、暫時漏一兩幀」的情況，不是放寬偵測門檻，誤判的空板訊號本身
// 跟「漏判」是兩回事，不會因為這個設定而增加。3 幀約對應 4x4(60Hz) 下
// 50ms，大約是 CONTROL_PERIOD_MS 的 2.5 倍，數值為保守起始猜測，需上機
// 驗證。
static constexpr int BALL_MISS_TOLERANCE_FRAMES = 3;

// 軌跡連續性放寬 MIN_ZONES：2026-12-03 實機量測確認，空板鏡面殘留的強度
// 跟真球幾乎完全重疊（強度本身分不出來），不能直接放寬 BALL_MIN_ZONES_*
// 讓 bestSize=1 的候選一律算數，否則空板雜訊會變成常態性誤判。改成只有
// 「最近穩定追蹤到球、而且這一幀的候選位置離最近一次信任的位置夠近」才
// 接受 bestSize<MIN_ZONES 的候選（main.cpp 用 BallEstimate::bestSize/
// gridX/gridY/xMm/yMm 自己判斷，BallPositionEstimator 本身維持無狀態）。
// 鏡面殘留固定在視野中心附近、不會跟著一個正在被追蹤的球移動，這個半徑
// 內的候選正常情況下不會是鏡面殘留。暫時沿用 BALL_MAX_JUMP_MM 的量級，
// 是保守起始猜測，需要上機驗證。
static constexpr float BALL_TRACK_CONTINUITY_RADIUS_MM = 20.0f;

// 感測器座標轉平台座標：先翻轉，再逆時針旋轉。
static constexpr float SENSOR_ROTATION_DEG = 0.0f;
static constexpr bool SENSOR_FLIP_X = true;
static constexpr bool SENSOR_FLIP_Y = false;

// PCA9685 與伺服脈寬。
static constexpr uint8_t PCA9685_ADDRESS = 0x40;
static constexpr uint16_t SERVO_PWM_FREQ_HZ = 50;
static constexpr uint16_t SERVO_MIN_US = 500;
static constexpr uint16_t SERVO_MAX_US = 2500;

// 腳 1/2/3 在 PCA9685 的 channel。俯視逆時針排列：腳 2 在 +X 軸，腳 1 在
// 120 度，腳 3 在 240 度。
static constexpr uint8_t SERVO_CHANNEL[3] = {0, 1, 2};

// 伺服角度設定，三層由寬到窄：
//   SERVO_HARD_*  伺服本身的物理極限，只用於脈寬換算的刻度（0~180 對應
//                 SERVO_MIN_US~SERVO_MAX_US），不要當成可用範圍。
//   SERVO_SAFE_*  **安全角度**。ServoMotor::setAngle() 的最終夾限，任何模組
//                 （含 a / d 指令與未來新增的模式）送進來的角度都會被夾在這個
//                 範圍，是保護機構的最後一道防線。
//   SERVO_RANGE_* 運動學的工作範圍，填入 SERVO_CAL_DEFAULT 的 minDeg/maxDeg，
//                 用於判斷姿態是否可達。必須落在安全角度之內。
static constexpr float SERVO_HARD_MIN_DEG = 0.0f;
static constexpr float SERVO_HARD_MAX_DEG = 180.0f;
static constexpr float SERVO_SAFE_MIN_DEG = 10.0f;
static constexpr float SERVO_SAFE_MAX_DEG = 170.0f;
static constexpr float SERVO_RANGE_MIN_DEG = 10.0f;
static constexpr float SERVO_RANGE_MAX_DEG = 170.0f;

// 伺服校正：角度 = neutral + gain * (模型角 - 水平時的模型角) + offset，
// 再限制在 [minDeg, maxDeg]。gain 為 +1 或 -1（馬達裝反時用 -1）。
struct ServoCal {
    float neutral;
    float gain;
    float offset;
    float minDeg;
    float maxDeg;
};

// neutral 統一為 90，各馬達的差異以 offset 補償。gain 為 -1：伺服角度增加時
// 連桿向下，與運動學的模型角方向相反，所以反轉輸出（不影響水平原點）。
// 2026-12-02（撤回）：曾短暫把 gain 改成 1，想修「平台重新安裝後 h 方向反
// 了」的問題（實機用 ToF 量中心距離驗證過：gain=-1 時 h 25→100 距離反而從
// ~111mm 降到 ~65mm）。但 modelToServo() 的 gain 是高度（對稱伸展）跟傾斜
// （差動伸展）共用同一條公式，翻轉 gain 沒辦法只修高度方向、必然連帶翻轉
// 傾斜方向——改完後自動平衡時球會被往外推出平台，證實傾斜方向原本是對的，
// 問題不在這裡。先改回 -1，高度方向的真正原因待查（可能在球位置座標對應
// 或別處，不是伺服增益）。
static constexpr ServoCal SERVO_CAL_DEFAULT[3] = {
    {90.0f, -1.0f, 26.0f, SERVO_RANGE_MIN_DEG, SERVO_RANGE_MAX_DEG},
    {90.0f, -1.0f, 22.5f, SERVO_RANGE_MIN_DEG, SERVO_RANGE_MAX_DEG},
    {90.0f, -1.0f, 25.0f, SERVO_RANGE_MIN_DEG, SERVO_RANGE_MAX_DEG},
};

// 平台機構尺寸，符號對應 PlatformKinematics。MAX_TILT_DEG 會再與運動學
// 可達的最大傾角取小。
static constexpr double PLATFORM_TOP_RADIUS_MM = 90.014;  // lp
static constexpr double PLATFORM_TOP_ARM_MM = 62.0;       // l1
static constexpr double PLATFORM_BOTTOM_ARM_MM = 45.0;    // l2
static constexpr double PLATFORM_BASE_RADIUS_MM = 40.0;   // lb
static constexpr float PLATFORM_DEFAULT_HEIGHT_MM = 80.0f;
static constexpr float MAX_TILT_DEG = 20.0f;

// 平台高度上下限：**這裡是唯一來源**，main.cpp 的 minUsableHeight()/
// maxUsableHeight() 直接回傳這兩個值，不再被運動學或伺服掃描覆寫，GUI 也改為
// 從 STAT 讀取而不是自己抄一份。h 越大＝平台越高。
//
// 設定超出機構實際能力時韌體不會阻擋，只會在開機時警告，因為那無法自動判斷
// （Config 的機構尺寸可能與實體不符）。兩個已知的參考點：
//   * 機構奇異點 sqrt(l1^2 - (lb + l2 - lp)^2)（目前尺寸下約 60.5 mm）：擺臂
//     轉到水平，模型角達到 90 度的死點。低於它的高度在另一個解分支上，送出的
//     伺服角度同時也對應上分支的某個高度，平台會停在上分支那一個。
//   * 伺服角度：高度太高時水平姿態就會超出 SERVO_RANGE_*（目前約 96.9 mm）。
// 擺臂末端能不能擺到基座平面以下。false（預設）時模型角上限為 90 度（擺臂水
// 平），對應的平台高度約 sqrt(l1^2 - (lb + l2 - lp)^2)＝60.5 mm；低於它求解器
// 會跳到鏡像解，模型角與伺服角反向，實際高度與指令不符（擺臂水平本身在機構上
// 沒有特殊性，不是力學死點——死點是擺臂與連桿共線）。
//
// 設為 true 時取負根，擺臂可擺到水平線以下，模型角 > 90，平台能降到約 40 mm
// （伺服角仍在安全範圍內，不需要重新安裝舵機）。**開啟前必須先確認擺臂往下擺
// 時不會撞到底板或結構件**，可用 d 指令手動轉到對應角度檢查。
static constexpr bool ALLOW_ARM_BELOW_BASE = true;

// 擺臂水平（模型角 90 度、取負根切分支）的交界高度，main.cpp 的
// armBelowBaseFor()/warnHeightRange() 用它決定何時切換分支，預設 0 表示用
// kinematics.minHeight() 自動算（公式：sqrt(l1^2-(lb+l2-lp)^2)）。
// 2026-12-02（撤回）：平台重新安裝、lp 從 71.25 改成 90.014 後，用 ToF 量
// 不透明物距離細掃 h=25~55（2mm 一步）發現 h≈43mm 有個對稱波峰，一度以為
// 那是「要切分支」的交界，改這個常數覆寫成 43 試過——結果在 43 附近反而多
// 出一個新的凹陷（94→101→108 又彈回去），證實這個波峰跟分支（正根/負根）
// 無關：用原本的 61.8 當分支切換點時，h=43~90 這整段其實是同一個分支內平滑
// 單調（只是方向是反的，見 PLATFORM_MIN_HEIGHT_MM 的說明），h≈43 是這個分支
// 自己內部真實存在的機構死點，不是分支選錯。所以改回 0（自動算），用
// PLATFORM_MIN_HEIGHT_MM 把死點以下的範圍整個排除，而不是在這裡切分支。
static constexpr float KINEMATICS_SINGULARITY_HEIGHT_MM = 0.0f;

// 高度下限。ALLOW_ARM_BELOW_BASE 為 false 時不要低於 62（60.5 是模型角 90 度
// 的交界，留約 2 度餘裕）；設為 true 後可往下放寬。
//
// 2026-12-02：lp 改成 90.014 後，用 ToF 實測發現 h≈43mm 是機構內部真實存在
// 的死點（不是分支選擇問題，見 KINEMATICS_SINGULARITY_HEIGHT_MM 的說明）：
// h 從 43 往下，真實高度反而上升；h 從 43 往上到硬極限 ~94.6mm，真實高度
// 單調下降（方向跟 h 的數字相反，但至少是可預期的單調關係）。下限設在死點
// 之上一點（43 + 餘裕），把「先上升碰到死點」這段完全排除在允許範圍外，
// 不要讓 h 同時橫跨兩種行為。上限收到硬極限
// maxHeight()＝sqrt((l1+l2)^2-(lp-lb)^2)≈94.6mm 以內（留餘裕，原本放寬到
// 140 只是尚未知道真正極限時的暫定值，computeMaxTilt() 在接近 94.6 時也會
// 自動歸零擋下，這裡收緊純粹是讓上下限整個落在機構真正可達的範圍內）。
//
// main.cpp 的 toInternalHeight() 會把使用者輸入/看到的高度數字，鏡像成運動
// 學實際要用的高度（鏡像軸是這兩個常數的中點）——因為實測 h 越大、平台反而
// 越低，翻伺服 gain 去修會連帶把傾斜方向也翻壞（已驗證），所以改成只在這一
// 層做鏡像，運動學本身與傾斜方向完全不受影響。這兩個常數同時是「使用者輸入
// 範圍」跟「鏡像軸」，改動時兩者要一起考慮：改下限會讓上限那一側的使用者
// 數字對應到的真實高度跟著變。
static constexpr float PLATFORM_MIN_HEIGHT_MM = 30.0f;
static constexpr float PLATFORM_MAX_HEIGHT_MM = 100.0f;
static constexpr float HEIGHT_SCAN_STEP_MM = 0.1f;

// 逆向運動學求最大傾角（computeMaxTilt）的二分搜尋範圍、收斂門檻、方向取樣
// 間隔與安全餘裕。
static constexpr float KINEMATICS_TILT_SEARCH_MAX_DEG = 25.0f;
static constexpr float KINEMATICS_TILT_TOLERANCE_DEG = 0.05f;
static constexpr int KINEMATICS_TILT_PHI_STEP_DEG = 10;
static constexpr float KINEMATICS_TILT_MARGIN_DEG = 0.5f;

// PID：輸入為球位置誤差 (mm)，輸出為平台傾角 (度)。
// kp 單位為度/mm，ki 為度/(mm*s)，kd 為度/(mm/s)。
static constexpr float BALANCE_TARGET_X = 0.0f;
static constexpr float BALANCE_TARGET_Y = 0.0f;
static constexpr float PID_KP = 0.12f;
static constexpr float PID_KI = 0.00f;
static constexpr float PID_KD = 0.04f;
static constexpr float PID_OUTPUT_ALPHA = 1.0f;        // 輸出低通，1 = 不濾波。
static constexpr float PID_D_ALPHA = 1.0f;             // 微分項低通。
static constexpr float PID_INTEGRAL_LIMIT_DEG = 2.0f;  // 積分項貢獻上限。

// 開迴路驗證（w、v 指令，不讀球位置）：圓錐傾斜掃掠讓球沿盤緣繞圈，用來在調
// PID 之前確認座標系符號與伺服方向；高度振盪用來確認伺服是否快得足以把球彈
// 起來。
//
// 週期下限同時受伺服速度與控制週期限制：每個週期只有
// 週期/CONTROL_PERIOD_MS 步，掃掠 0.5 秒是 25 步/圈（每步 14 度），再短會變成
// 一格一格跳。振盪是單軸來回，步數可以少一些，所以下限分開設。
static constexpr float SWEEP_TILT_DEG = 5.0f;
static constexpr float SWEEP_PERIOD_S = 2.0f;
static constexpr float SWEEP_MIN_PERIOD_S = 0.5f;
static constexpr float HOP_AMPLITUDE_MM = 5.0f;
static constexpr float HOP_PERIOD_S = 0.5f;
static constexpr float HOP_MIN_PERIOD_S = 0.2f;

// 下 w / v 指令時檢查「整段軌跡是否都在伺服角度範圍內」的取樣間隔，以及被拒絕
// 時回報「目前可用到多少」所用的掃描步進與上限（見 main.cpp 的
// poseWithinServoRange / usableSweepTilt / usableHopAmplitude）。
static constexpr float SWEEP_PHI_CHECK_STEP_DEG = 1.0f;
static constexpr float RANGE_SCAN_TILT_STEP_DEG = 0.5f;
static constexpr float RANGE_SCAN_PHI_STEP_DEG = 5.0f;
static constexpr float RANGE_SCAN_AMP_STEP_MM = 0.5f;
static constexpr float RANGE_SCAN_AMP_MAX_MM = 40.0f;

// 閉迴路球繞圈（q 指令，需 USE_IR_SENSOR 才有連續的球位置回饋）：不是新控制
// 器，沿用現有的 BalanceController，只是把目標點換成繞 (targetX, targetY)
// 轉動的函式——微分項取的是球的量測值變化（BalanceController::update() 本來
// 就這樣寫），移動目標點不會造成微分項暴衝，所以延遲只來自原本就有的控制迴圈
// （CONTROL_PERIOD_MS），沒有額外引入大延遲。下面兩個是保守的起始猜測，沒有
// 機構上的限制，需要上機測試再調整。
// 閉迴路彈跳（j 指令）。垂直是正弦振盪——實測開迴路的 v 指令就能讓球自己鎖
// 相（彈跳球映射的週期-1 吸引子），所以回授不去抓個別撞擊時機（那會被
// ToF 60Hz + 50Hz PWM 的 ±13ms 抖動卡死），只做兩件事：
//   水平：沿用既有 PID 把球留在盤上（與 MODE_BALL 相同）
//   垂直：量飛行時間推估彈跳高度，緩慢修正振幅
static constexpr float BOUNCE_AMPLITUDE_MM = 14.0f;  // 初始振幅
static constexpr float BOUNCE_PERIOD_S = 0.3f;
static constexpr float BOUNCE_MIN_PERIOD_S = 0.2f;
static constexpr float BOUNCE_AMP_MIN_MM = 4.0f;
// 19 而非 20：預設高度 82.6 下 20mm 的水平姿態已超出伺服角度範圍。注意振幅
// 越大、彈跳中能用的傾角越小（82.6mm 時振幅 14 只剩 4.5 度），要邊彈邊控水平
// 建議先把高度降到 70 左右，那裡振幅 14 仍有滿檔 15 度。
static constexpr float BOUNCE_AMP_MAX_MM = 19.0f;
// mm 振幅 / mm 高度誤差。量測噪聲約 ±4.5mm（飛行時間兩端各 ±1 幀），增益要夠
// 低才不會把噪聲灌進振幅：0.05 收斂約 47 次撞擊（14 秒）、穩態 ±1.6mm，0.5 會
// 放大成 ±18mm。設 0 則只量測與回報、不調整振幅。
static constexpr float BOUNCE_AMP_GAIN = 0.05f;
// 球離開偵測超過這個時間才算一次飛行（濾掉單幀掉幀）。
// 主動鎖相。球靠近板面才偵測得到，所以「有球」的區間包住撞擊，取中點當撞擊
// 時刻（誤差約 ±1 幀）。單次量測很粗，靠低增益累積多次撞擊平均掉。
//
// 相位定義：h = height + A*sin(2*pi*phi)，速度正比 cos(2*pi*phi)。
// 穩定需要「上行且減速中」= phi 落在 0~0.25：球早到 -> 平台速度更大 -> 彈更高
// -> 下次更晚到，形成自我修正。0.125 是上行中段、已開始減速。
// BOUNCE_PHASE_GAIN 設 0 則只量測與回報，不主動修正（靠物理自然鎖相）。
static constexpr float BOUNCE_PHASE_TARGET = 0.125f;
static constexpr float BOUNCE_PHASE_GAIN = 0.15f;
// 單次修正的頻率偏移上限（相對值）。限制它才不會在誤差大時把正弦拉得太快。
static constexpr float BOUNCE_RATE_LIMIT = 0.30f;

static constexpr uint32_t BOUNCE_MIN_FLIGHT_MS = 40;
static constexpr uint32_t BOUNCE_MAX_FLIGHT_MS = 1200;

static constexpr float ORBIT_RADIUS_MM = 20.0f;
static constexpr float ORBIT_PERIOD_S = 3.0f;
static constexpr float ORBIT_MIN_PERIOD_S = 2.0f;
// 40 原本只是保守的起始猜測，沒有機構上的限制（見下方 ORBIT_FEEDBACK_MODE_
// DEFAULT 之前的說明）。放寬到 150 供實機測試；但感測器視野（TOF_FOV_DEG=
// 60°，單邊）在預設高度下的半視野半徑約 60~75mm，超過這個距離球會離開視野
// 偵測不到，跟這裡的上限無關——半徑設太大時球可能繞到一半就偵測不到，不是
// bug。
static constexpr float ORBIT_MAX_RADIUS_MM = 150.0f;

// q 指令下達後，先收斂到角度 0、半徑 ORBIT_RADIUS_MM（實際用指令給的半徑）
// 的固定點，球進入這個容許誤差內才算到位、開始真正轉動；逾時也會強制開始
// （用當下角度當起始相位），避免球一直偵測不到時永遠卡在收斂階段。皆為
// 保守起始猜測，需上機驗證。
static constexpr float ORBIT_SETTLE_TOLERANCE_MM = 5.0f;
static constexpr uint32_t ORBIT_SETTLE_TIMEOUT_MS = 6000;

// 重力加速度 (mm/s^2)，g = 9.81 m/s^2。供繞圈前饋與彈跳高度估算共用。
static constexpr float GRAVITY_MM_S2 = 9810.0f;

// 繞圈前饋：純閉迴路追一個跑動目標點，P 項需要持續的位置誤差才能撐住非零
// 加速度，容易跟不上、過衝（實測半徑 30mm/週期 3s 時球衝到離圓心 100mm 以
// 上）。改成把「半徑/週期」直接換算成理論上維持等速圓周運動所需的向心傾
// 角——方向隨角度旋轉、大小固定，像是前饋版的 w 指令——再疊加閉迴路修正，
// 閉迴路只需要修正前饋算錯的殘差。
//
// 模型：球視為沿斜面無滑動滾動的薄殼空心球（乒乓球，I = 2/3 m r^2），
// a = g sinθ / (1 + I/(m r^2)) = (3/5) g sinθ。等速圓周運動需要的向心加速
// 度 = ω^2 r（ω = 2π/週期），方向永遠指向圓心，所以前饋傾角
// = asin(ω^2 r / (ORBIT_FF_GRAVITY_SCALE * g))，再乘上 ORBIT_FF_GAIN（模型
// 跟實際不符時整體校正用，1.0 = 不額外縮放）。兩者都可用 q 指令的第 4 個
// 參數覆寫 FF_GAIN（見 main.cpp 的 'q' 指令）。
static constexpr float ORBIT_FF_GRAVITY_SCALE = 0.6f;  // 3/5，薄殼球
static constexpr float ORBIT_FF_GAIN = 1.0f;

// 閉迴路修正量的算法（q 指令第 3 個參數選，預設 0；三種都沒有實機驗證過，
// 先都做出來上機比較再決定）：
//   0 = 向量誤差：球與「瞬時指令位置」的誤差向量，跟前饋疊加之前的做法
//       相同，沿用既有 BalanceController（kp/ki/kd 皆為 p 指令可調的 pid.*）。
//   1 = 半徑誤差：球到圓心的距離 - 半徑（純量），方向沿半徑方向（偏遠就往
//       圓心推、偏近就往外推），完全不管球目前在圓周上的相位——相位全部交
//       給前饋維持。只有 P，增益沿用 pid.kp，輸出套 pid.outputAlpha 濾波。
//   2 = 極座標分解：把誤差拆成徑向（跟模式 1 相同）與切向／相位（球目前角度
//       跟瞬時指令角度的差，乘上半徑換成弧長誤差，推切線方向，落後就加速、
//       超前就減速），兩個方向各自獨立的增益，比模式 0 的單一向量更好調
//       （模式 0 相位落後較多時誤差向量會偏掉，變成同時在修半徑和相位）。
//       徑向、切向增益分別見 ORBIT_RADIAL_KP_DEFAULT／ORBIT_TANGENT_KP_DEFAULT
//       （可由 q 指令第 5、6 個參數覆寫）。
//
//       模式 1/2（極座標）比模式 0（卡式）更難控，根本原因不是增益沒調好，
//       是座標轉換本身的問題：(a) 角度/半徑方向用 atan2(by,bx) 算，球越靠近
//       圓心，位置量測噪訊換算成角度誤差被放大 ≈ atan(噪訊/距離)，圓心是個
//       座標奇異點（ORBIT_CENTER_DEADBAND_MM 就是為了繞開這個問題加的補丁，
//       卡式座標沒有這種奇異點）。(b) 真實的極座標動力學是
//       r'' - r·θ'² = a_r、r·θ'' + 2r'·θ' = a_θ（離心、科氏耦合項），徑向
//       跟切向不是兩個獨立的 1D 系統，但這裡的控制律把它們當獨立系統各自做
//       P/D，等於只在「球當前半徑剛好等於目標半徑」這一個操作點附近線性化，
//       離開這個操作點（球飄離圓周時）耦合項就跟著變，不是固定的線性系統。
//       (c) 模式 2 的切向只有 Kp、沒有 Kd（跟下面 ORBIT_RADIAL_KD_DEFAULT 的
//       結論「純 P 沒有阻尼只會震盪/過衝」矛盾），阻尼先天不足。(d) 整套控
//       制律是另外獨立寫的（徑向/切向增益、自己的濾波狀態），沒有繼承
//       MODE_BALL 已經調好、驗證過的 kp/kd 穩定性，等於要重新做一次完整的
//       控制器設計與調參。
//
//       模式 0（卡式）則完全重用既有的 BalanceController：把「追一個繞圈的
//       目標點」化簡成「追蹤一個已知函式 target(t) 的移動參考點」，誤差
//       errX = x - target(t) 全程留在固定（不隨角度轉動）的 x/y 基底下，動
//       力學維持線性時不變（LTI），不會有 (a)(b) 的奇異點跟操作點相依耦合
//       問題；代價是當目標點轉動夠快時，P 項追一個持續移動的參考天生需要
//       跟增益成反比的穩態相位滯後才有輸出，這是模式 0 需要前饋的理由（見
//       下方），不是模式 0 本身不穩定。
//   3 = 受迫二階震盪（driven damped oscillator）：跟 0/1/2 完全不同的設
//       計，不會疊加前饋，也不會讓閉迴路去追一個移動的目標點——PID 全程只
//       負責把球穩定在固定圓心（跟 MODE_BALL 完全相同的回授），旋轉完全由
//       疊加在輸出上的「開迴路驅動向量」A·(cos ωt, sin ωt) 產生。
//
//       物理模型：小角度下平台傾角 θ(rad) 換算成球的加速度 a = gEff·θ
//       （gEff = ORBIT_FF_GRAVITY_SCALE·g，跟前饋用的薄殼滾動因子相同）；
//       PID 輸出本身是 -kp·(x-center) - kd·x'（ki 在對稱運動下平均誤差趨近
//       0，忽略），所以球在圓心附近的位移 x~ = x-center 滿足二階線性方程
//       x~'' + gEff·kd_rad·x~' + gEff·kp_rad·x~ = gEff·A_rad·cos(ωt)
//       （kp_rad/kd_rad 是 pid.kp/pid.kd 換算成弧度制），正是標準的「受迫
//       阻尼震盪」：自然頻率 ωn = sqrt(gEff·kp_rad)、阻尼 2ζωn = gEff·kd_rad，
//       穩態振幅 R = gEff·A_rad / sqrt((ωn²-ω²)² + (2ζωn·ω)²)。
//
//       給定想要的半徑 R 跟週期（ω=2π/週期），main.cpp 即時用目前的
//       pid.kp/pid.kd 反解出需要的驅動角度 A（改 kp/kd 會自動更新，不需要
//       另外調 A）。注意：只有阻尼係數 ζ = (gEff·kd_rad)/(2ωn) < 1/√2（欠
//       阻尼）時，|X(ω)| 才會在 ω=ωn 附近出現真正的共振峰；用目前驗證過的
//       預設增益（kp=0.12, kd=0.06）算出來 ζ≈0.88（過阻尼），對 ω 是單調
//       遞增、沒有共振峰，驅動需求反而在週期拉得很長（ω→0）時最小。
//
//       這個模式真正的優勢跟共振放大沒有必然關係，是「驅動角度的量級」：
//       模式 0 的純前饋只補償等速圓周運動本身需要的向心加速度 ω²R，半徑
//       小、週期長時這個加速度可以任意小，算出來的前饋角度也跟著趨近 0
//       （例如半徑 5mm、週期 3s 只需要 0.21°，遠低於實測的伺服解析度
//       ~0.5°）；模式 3 的驅動角度則是在對抗閉迴路本身的彈簧項 kp·R（跟
//       「把球維持在偏離圓心 R 的靜止位置」需要的傾角同量級），同一個案例
//       算出來是 0.74°，即使在過阻尼、沒有共振加成的情況下也還是比純前饋
//       高出 3 倍以上、落在伺服解析度之上。要讓共振加成真的發生，需要刻意
//       調低 kd/kp 比值（犧牲阻尼）另外調一組驅動用的增益，目前沒有這麼
//       做；以上皆為 host 端對線性模型的數值積分驗證（非代數公式自洽），
//       實際機構（摩擦、間隙、非線性、乒乓球滾動模型誤差）跟這個線性模型
//       的吻合程度還沒有實機數據，需要上機驗證。
//
// 模式 0/1/2 都疊加同一份前饋（present 時才加，見 main.cpp），不是「要不要
// 前饋」的二選一；把 q 的第 4 個參數（前饋增益）設成 0 就能測「純閉迴路、
// 沒有前饋」的版本，不需要另外的開關——前饋存在的理由是純 P 閉迴路追一個持
// 續轉動的目標角度本質上是在追斜坡（ramp）輸入，天生需要跟增益成反比的穩態
// 相位滯後才能產生輸出，增益不夠高會跟不上，增益太高（尤其疊加濾波延遲後）
// 容易震盪；前饋先把維持等速轉動需要的力算出來，閉迴路只需修殘差，增益可以
// 小很多、更穩。模式 3 是完全獨立的開迴路驅動機制，見上方說明，不套用這套
// 前饋。
static constexpr int ORBIT_FEEDBACK_MODE_DEFAULT = 0;

// 模式 1/2 的徑向增益、模式 2 的切向增益（度/mm，可由 q 指令第 5、6 個參數
// 覆寫）。預設都沿用 pid.kp 只是圖個合理起始值——實測半徑 20mm/週期 5s 時，
// 球會繞著轉但徑向守不住（跑到 60mm 外、飛出視野），tilt 全程只有個位數度
// （遠低於 maxTilt），代表不是飽和問題，是徑向增益對「動態守住半徑」這個
// 任務太弱（pid.kp 原本是為了「靜止點收斂」調的，球持續繞圈帶著動量，需要
// 的修正力顯然要更大）。兩個方向原本就該分開調，不要再共用 pid.kp／跟著
// p 指令的全域 kp 一起變動。
static constexpr float ORBIT_RADIAL_KP_DEFAULT = PID_KP;
static constexpr float ORBIT_TANGENT_KP_DEFAULT = PID_KP;

// 模式 1/2 徑向的阻尼（度/(mm/s)，可由 q 指令第 7 個參數覆寫）。徑向這條軸
// 跟 MODE_BALL 一樣是「傾角 -> 加速度」的雙重積分系統，純 P 沒有阻尼只會
// 震盪/過衝——實測把 ORBIT_RADIAL_KP_DEFAULT 從 0.12 調到 0.35 後，球從
// 中心衝出到 24.5mm 外飛出視野只花 0.7 秒，調大增益反而更快飛出去，證實
// 問題是缺阻尼不是增益不夠。預設沿用 PID_KD（單位相同），需要上機驗證。
static constexpr float ORBIT_RADIAL_KD_DEFAULT = PID_KD;

// 球到圓心距離小於這個值時暫停模式 1/2 的修正、只留前饋：角度（以及半徑
// 方向）的量測誤差 ≈ atan(位置噪訊 / 距離)，距離越小誤差越大，接近圓心時
// 方向量測被噪訊主導，修正反而會把噪訊灌進輸出。目前還沒有實測過球在繞圈
// 時的實際位置噪訊量級，5mm 是粗略的起始猜測，需要上機驗證調整。
static constexpr float ORBIT_CENTER_DEADBAND_MM = 5.0f;
