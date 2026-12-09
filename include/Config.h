// 全專案共用設定（腳位、感測器、機構尺寸、伺服校正、PID 預設值）。
// 單位：長度 mm、角度 度、週期 ms。球位置以盤面中心為原點。

#pragma once

#include <Arduino.h>

// 主控制迴圈。USE_IR_SENSOR 為 false 時改由序列埠手動輸入球位置。
static constexpr long SERIAL_BAUD = 115200;
static constexpr uint32_t CONTROL_PERIOD_MS = 20;
static constexpr uint32_t STAT_PERIOD_MS = 100;
// DATA（距離矩陣）的最小輸出間隔：只節流送給 GUI 畫熱圖的部分，球位置估測仍
// 以感測器全速執行。太頻繁會塞爆序列埠 TX 緩衝區、拖慢 loop()；0 = 每幀都送。
static constexpr uint32_t DATA_PERIOD_MS = 50;
static constexpr bool USE_IR_SENSOR = true;

// 開機後維持水平、不自動平衡；輸入 r（或 GUI「自動平衡」）才開始。
static constexpr bool AUTO_BALANCE_AT_BOOT = false;

// I2C 匯流排：VL53L7CX 用 Wire，PCA9685 用獨立的 Wire1，避免伺服雜訊/傳輸時間
// 干擾感測器。
static constexpr uint8_t TOF_I2C_SDA_PIN = 22;
static constexpr uint8_t TOF_I2C_SCL_PIN = 21;
// 850kHz 是實測可用的最高時脈（1MHz 會找不到裝置）；頻率越高，讀取整個結果
// 緩衝區越快、越不會阻塞 loop()。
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

// 銳化會把距離很近、互相重疊的目標標成無效（透過壓克力板量測時，板子跟球
// 靠得很近），必須關閉。
static constexpr uint8_t TOF_SHARPENER_PERCENT = 0;

// 區域有效性篩選：距離 (mm) 與 signal_per_spad。板子鏡面反射強度可達數萬，
// 上限因此放寬，尖峰交給估測器處理。門檻是在 PLATFORM_DEFAULT_HEIGHT_MM 量
// 測校正的，會依目前高度與基準高度的差距平移，見 IRSensorArray::setHeight()。
static constexpr int TOF_FILTER_MIN_DISTANCE = 10;
static constexpr int TOF_FILTER_MAX_DISTANCE = 500;
static constexpr int TOF_FILTER_MIN_STRENGTH = 1;
static constexpr int TOF_FILTER_MAX_STRENGTH = 1000000;

// 球偵測（BallPositionEstimator）：強度取 log10(signal_per_spad)，8x8/4x4 各
// 一組參數，皆以實測空板/球的強度分布校正：
//   SPIKE_JUMP 比鄰居中位數高這麼多視為鏡面尖峰；RISE 區塊門檻 = 背景（最低
//   1/8 強度）+ RISE；MIN_PEAK 門檻下限；MIN_ZONES 最小連通區塊大小。
static constexpr float BALL_SPIKE_JUMP_LOG10_8X8 = 1.0f;
static constexpr float BALL_RISE_LOG10_8X8 = 0.6f;
static constexpr float BALL_MIN_PEAK_LOG10_8X8 = 2.9f;
static constexpr int BALL_MIN_ZONES_8X8 = 3;
static constexpr float BALL_SPIKE_JUMP_LOG10_4X4 = 2.0f;
static constexpr float BALL_RISE_LOG10_4X4 = 0.4f;
static constexpr float BALL_MIN_PEAK_LOG10_4X4 = 2.8f;
static constexpr int BALL_MIN_ZONES_4X4 = 2;

// 次格點內插的軟性權重地板：重心除了區塊本身，也把外圍一圈鄰居（強度 >
// 門檻-這個值）納入加權，讓只有 1 格過門檻時也能內插出次格點位置，同時不把
// 離門檻太遠的背景雜訊算進去。
static constexpr float BALL_CENTROID_SOFT_MARGIN_LOG10 = 0.3f;

// 球位置輸出的指數平滑（套在估測器算完之後）：球停在格點邊界時重心會在兩個
// 離散值間跳動，用濾波平均掉。1.0 = 不濾波；沒偵測到球時重置，避免消失期間
// 的位移被當成瞬間移動。
static constexpr float BALL_POSITION_ALPHA = 0.5f;

// 單幀突波濾除：單幀跳超過這個距離就丟棄整幀（維持上次濾波值），下一幀還是
// 跳這麼遠才真的採用；跟指數平滑互補，專擋真正的單幀異常。
static constexpr float BALL_MAX_JUMP_MM = 5.0f;

// 漏幀容忍（coasting）：球在邊緣時估測器偶爾因連通區塊太小而漏判一幀，連續
// 漏判在這個幀數以內時維持上一個已知位置，不讓 BalanceController 把它當
// 「球真的不在」而重置積分/微分；超過才真的判定消失。
static constexpr int BALL_MISS_TOLERANCE_FRAMES = 3;

// 軌跡連續性：只有「最近穩定追蹤到球、且候選位置離最近信任位置夠近」時，才
// 接受 bestSize<MIN_ZONES 的弱候選（main.cpp 處理，估測器本身維持無狀態）。
// 不能直接放寬 MIN_ZONES——空板鏡面殘留的強度跟真球幾乎重疊，會變成常態性
// 誤判；但鏡面殘留固定不動，這個半徑內的候選正常情況下不會是它。
static constexpr float BALL_TRACK_CONTINUITY_RADIUS_MM = 20.0f;

// 鏡頭球位置輸入（host 端用 OpenCV 二值化找球心，見 script/camera_ball/）：
// i 指令切換球位置來源（ir/cam），e 指令持續推送偵測結果，已是平台座標
// （host 端自行做像素→mm 的透視校正，不套用下面的 SENSOR_ROTATION/FLIP，那
// 是給 ToF 感測器座標用的）。逾時沒收到任何 e 指令（不論有沒有偵測到球）就
// 視為 host 斷線，強制球不在，避免卡在最後一次「有球」的狀態一直不放。
static constexpr uint32_t CAMERA_BALL_TIMEOUT_MS = 500;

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
static constexpr uint8_t SERVO_CHANNEL[3] = {1, 2, 3};

// 伺服角度設定，三層由寬到窄：
//   SERVO_HARD_*  伺服物理極限，只用於脈寬換算刻度，不是可用範圍。
//   SERVO_SAFE_*  安全角度，ServoMotor::setAngle() 的最終夾限（所有模組共用）。
//   SERVO_RANGE_* 運動學工作範圍，填入 SERVO_CAL_DEFAULT 的 minDeg/maxDeg。
static constexpr float SERVO_HARD_MIN_DEG = 0.0f;
static constexpr float SERVO_HARD_MAX_DEG = 180.0f;
static constexpr float SERVO_SAFE_MIN_DEG = 10.0f;
static constexpr float SERVO_SAFE_MAX_DEG = 170.0f;
static constexpr float SERVO_RANGE_MIN_DEG = 10.0f;
static constexpr float SERVO_RANGE_MAX_DEG = 170.0f;

// 伺服校正：角度 = neutral + gain * (模型角 - 水平時的模型角) + offset，再
// 夾限在 [minDeg, maxDeg]。gain 為 +1 或 -1（馬達裝反時用 -1）。
struct ServoCal {
    float neutral;
    float gain;
    float offset;
    float minDeg;
    float maxDeg;
};

// neutral 統一為 90，差異以 offset 補償。gain=-1：伺服角度增加時連桿向下，
// 與運動學模型角方向相反（翻轉 gain 來修高度方向會連帶翻壞傾斜方向，勿改）。
static constexpr ServoCal SERVO_CAL_DEFAULT[3] = {
    {90.0f, -1.0f, 26.0f, SERVO_RANGE_MIN_DEG, SERVO_RANGE_MAX_DEG},
    {90.0f, -1.0f, 22.5f, SERVO_RANGE_MIN_DEG, SERVO_RANGE_MAX_DEG},
    {90.0f, -1.0f, 25.0f, SERVO_RANGE_MIN_DEG, SERVO_RANGE_MAX_DEG},
};

// 平台機構尺寸，符號對應 PlatformKinematics。MAX_TILT_DEG 會再與運動學可達
// 的最大傾角取小。
static constexpr double PLATFORM_TOP_RADIUS_MM = 90.014;  // lp
static constexpr double PLATFORM_TOP_ARM_MM = 62.0;       // l1
static constexpr double PLATFORM_BOTTOM_ARM_MM = 45.0;    // l2
static constexpr double PLATFORM_BASE_RADIUS_MM = 40.0;   // lb
static constexpr float PLATFORM_DEFAULT_HEIGHT_MM = 80.0f;
static constexpr float MAX_TILT_DEG = 20.0f;

// 擺臂轉到水平（模型角 90 度）是機構的一個解分支交界，不是力學死點（死點是
// 擺臂與連桿共線）；跨過交界後求解器會跳到鏡像解、伺服角反向。預設只用正根
// （擺臂不低於水平）。開啟這個開關後可以取負根、跨過交界延伸到更低的高度
// （模型角可超過 90 度，伺服角仍在安全範圍）——**開啟前必須先確認擺臂往下
// 擺不會撞到底板或結構件**，可用 d 指令手動轉到對應角度檢查。
static constexpr bool ALLOW_ARM_BELOW_BASE = true;

// 上面那個交界的高度，main.cpp 的 armBelowBaseFor()/warnHeightRange() 用它
// 決定何時切換分支。0（預設）表示用 kinematics.minHeight() 自動算
// （sqrt(l1^2-(lb+l2-lp)^2)）；只有實測跟公式不符時才需要填覆寫值。
static constexpr float KINEMATICS_SINGULARITY_HEIGHT_MM = 0.0f;

// 平台高度上下限，唯一來源（main.cpp 的 minUsableHeight()/maxUsableHeight()
// 直接回傳，GUI 從 STAT 讀取，不再各自推導）。h 越大＝平台越高，但目前這組
// 機構尺寸下，使用者看到/輸入的 h 跟運動學實際要用的高度方向相反，
// main.cpp 的 toInternalHeight() 會先鏡像一次（鏡像軸是這兩個常數的中點），
// 運動學與伺服方向本身不受影響——改下限會讓上限那一側對應的實際高度跟著
// 變，兩者要一起考慮。超出機構實際能力時只在開機警告、不阻擋（無法自動判斷
// 機構尺寸是否與實體相符）。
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
// 起來。週期下限同時受伺服速度與控制週期限制（步數太少會一格一格跳）。
static constexpr float SWEEP_TILT_DEG = 5.0f;
static constexpr float SWEEP_PERIOD_S = 2.0f;
static constexpr float SWEEP_MIN_PERIOD_S = 0.5f;
static constexpr float HOP_AMPLITUDE_MM = 5.0f;
static constexpr float HOP_PERIOD_S = 0.5f;
static constexpr float HOP_MIN_PERIOD_S = 0.2f;
// 每個振盪週期結束後停在基準高度的休息時間（秒），0 = 不休息、連續振盪（舊行
// 為）。長時間連續振盪會讓伺服一直來回作功而發熱，插入休息讓馬達降溫。
static constexpr float HOP_REST_S = 0.0f;

// 下 w / v 指令時檢查「整段軌跡是否都在伺服角度範圍內」的取樣間隔，以及被拒絕
// 時回報「目前可用到多少」所用的掃描步進與上限（見 main.cpp 的
// poseWithinServoRange / usableSweepTilt / usableHopAmplitude）。
static constexpr float SWEEP_PHI_CHECK_STEP_DEG = 1.0f;
static constexpr float RANGE_SCAN_TILT_STEP_DEG = 0.5f;
static constexpr float RANGE_SCAN_PHI_STEP_DEG = 5.0f;
static constexpr float RANGE_SCAN_AMP_STEP_MM = 0.5f;
static constexpr float RANGE_SCAN_AMP_MAX_MM = 40.0f;

// 閉迴路球繞圈（q 指令，需 USE_IR_SENSOR）：沿用既有的 BalanceController，
// 只是把目標點換成繞 (targetX, targetY) 轉動的函式；微分項取球的量測值變化
// （BalanceController::update() 本來就這樣寫），移動目標點不會造成微分項
// 暴衝，延遲只來自既有的控制週期。
// 閉迴路彈跳（j 指令）：實測開迴路的 v 指令就能讓球自己鎖相（彈跳球映射的
// 週期-1 吸引子），回授不去抓個別撞擊時機（ToF 60Hz + 50Hz PWM 的 ±13ms 抖
// 動會卡死），只做兩件事：水平沿用既有 PID（跟 MODE_BALL 相同）；垂直量飛
// 行時間推估彈跳高度，緩慢修正振幅。
static constexpr float BOUNCE_AMPLITUDE_MM = 14.0f;  // 初始振幅
static constexpr float BOUNCE_PERIOD_S = 0.3f;
static constexpr float BOUNCE_MIN_PERIOD_S = 0.2f;
static constexpr float BOUNCE_AMP_MIN_MM = 4.0f;
// 振幅越大、彈跳中能用的傾角越小；要邊彈邊控水平建議先把高度降到 70 左右。
static constexpr float BOUNCE_AMP_MAX_MM = 19.0f;
// mm 振幅 / mm 高度誤差。量測噪聲約 ±4.5mm，增益要夠低才不會把噪聲灌進振幅
// （0.05 收斂約 47 次撞擊、穩態 ±1.6mm）。設 0 則只量測與回報、不調整振幅。
static constexpr float BOUNCE_AMP_GAIN = 0.05f;
// 球離開偵測超過這個時間才算一次飛行（濾掉單幀掉幀）。
static constexpr uint32_t BOUNCE_MIN_FLIGHT_MS = 40;
static constexpr uint32_t BOUNCE_MAX_FLIGHT_MS = 1200;
// 每個彈跳週期（相位走完一圈）結束後停在基準高度的休息時間（秒），0 = 不休
// 息、連續彈跳（舊行為）。休息期間平台維持水平高度，水平 PID 仍照常運作把球
// 維持在目標點；恢復時從相位 0 重新鎖相（原因同 HOP_REST_S）。
static constexpr float BOUNCE_REST_S = 0.0f;

// 球位置估測的距離窗（只在 j 模式套用，其他模式不受影響）：球彈起時與感測器
// 的距離持續變化，只保留落在這個區間內的區域再去找球，避免板面反光、機構
// 邊角等固定距離的雜訊被誤判成球。這跟 IRSensorArray::setHeight() 隨平台
// 高度平移的 TOF_FILTER_MIN/MAX_DISTANCE（感測器硬體層級的區域有效性）是
// 兩層獨立機制，這裡是絕對距離、不隨平台高度調整。下面這組是起始猜測，需要
// 上機依實際安裝高度與彈跳幅度調整。
static constexpr float BOUNCE_BALL_DIST_MIN_MM = 50.0f;
static constexpr float BOUNCE_BALL_DIST_MAX_MM = 300.0f;

// 距離變遠時訊號強度會變低，彈跳模式可用這組獨立門檻（而非
// BALL_MIN_PEAK_LOG10_4X4/8X8）取代一般模式的強度下限；預設先等於一般門檻，
// 若彈跳到遠端偵測不到球，可以調低這兩個值。
static constexpr float BOUNCE_BALL_MIN_PEAK_LOG10_4X4 = 2.0f;
static constexpr float BOUNCE_BALL_MIN_PEAK_LOG10_8X8 = BALL_MIN_PEAK_LOG10_8X8;

// 主動鎖相：相位定義 h = height + A*sin(2*pi*phi)，速度正比 cos(2*pi*phi)。
// 穩定需要「上行且減速中」= phi 落在 0~0.25，球早到會讓平台速度更大、彈更
// 高、下次更晚到，形成自我修正；0.125 是上行中段、已開始減速。GAIN 設 0 則
// 只量測與回報、不主動修正。RATE_LIMIT 限制單次修正的頻率偏移上限。
static constexpr float BOUNCE_PHASE_TARGET = 0.125f;
static constexpr float BOUNCE_PHASE_GAIN = 0.15f;
static constexpr float BOUNCE_RATE_LIMIT = 0.30f;

// v（MODE_HOP）與 j（MODE_BOUNCE）的三顆伺服各自延遲送出指令的時間（毫秒），
// 用來補償三顆伺服實際反應速度不同造成的不同步（例如某顆轉得比較快，讓它晚
// 一點收到指令，三顆的實際動作就能對齊）。索引是「腳索引」（0,1,2 對應腳
// 1/2/3，跟 model[]/servoCal[] 用的索引一致，是 SERVO_CHANNEL 轉換前的順
// 序，不是轉換後的 PCA9685 channel 編號）；main.cpp 的 applyTilt() 先用這
// 個索引延遲，writeServos() 才用 SERVO_CHANNEL[i] 轉成實際 channel 送出。
// 0 = 不延遲。只有這兩個模式套用，其他模式（t/w/q 等）不受影響。這組只是
// 開機預設值，執行中可用 y 指令（或 heatmap.py 的「馬達延遲」卡片）即時調整
// （main.cpp 的 motorBounceDelayMs[]），不會寫回這裡，重開機會回到這組預設。
static constexpr uint32_t MOTOR_BOUNCE_DELAY_MS_DEFAULT[3] = {0, 0, 0};
// 延遲緩衝區能覆蓋的最大延遲；超過會被夾限到這個值。
static constexpr uint32_t MOTOR_BOUNCE_DELAY_MAX_MS = 500;

static constexpr float ORBIT_RADIUS_MM = 20.0f;
static constexpr float ORBIT_PERIOD_S = 3.0f;
static constexpr float ORBIT_MIN_PERIOD_S = 2.0f;
// 無機構限制，純粹是感測器視野（半視野半徑約 60~75mm）——半徑設太大時球可能
// 繞到一半就偵測不到，不是 bug。
static constexpr float ORBIT_MAX_RADIUS_MM = 150.0f;

// q 指令下達後，先收斂到角度 0、半徑 ORBIT_RADIUS_MM 的固定點，進入容許誤差
// 才算到位、開始真正轉動；逾時也會強制開始（用當下角度當起始相位）。
static constexpr float ORBIT_SETTLE_TOLERANCE_MM = 5.0f;
static constexpr uint32_t ORBIT_SETTLE_TIMEOUT_MS = 6000;

// 重力加速度 (mm/s^2)。供繞圈前饋與彈跳高度估算共用。
static constexpr float GRAVITY_MM_S2 = 9810.0f;

// 繞圈前饋：純閉迴路追一個跑動目標點，P 項需要持續的位置誤差才能撐住非零加
// 速度，容易跟不上、過衝。改成把半徑/週期直接換算成理論上維持等速圓周運動
// 所需的向心傾角（方向隨角度旋轉、大小固定），再疊加閉迴路修正。
//
// 模型：球視為沿斜面無滑動滾動的薄殼空心球（乒乓球，I = 2/3 m r^2），
// a = g sinθ / (1 + I/(m r^2)) = (3/5) g sinθ。前饋傾角 = asin(ω^2 r /
// (ORBIT_FF_GRAVITY_SCALE * g))（ω=2π/週期），FF_GAIN 為整體校正用增益。
static constexpr float ORBIT_FF_GRAVITY_SCALE = 0.6f;  // 3/5，薄殼球
static constexpr float ORBIT_FF_GAIN = 1.0f;

// 閉迴路修正量的算法（q 指令第 3 個參數選，預設 0）：
//   0 = 向量誤差：球與瞬時指令位置的誤差向量，沿用既有 BalanceController。
//   1 = 半徑誤差：球到圓心的距離 - 半徑（純量），方向沿半徑方向；相位全部
//       交給前饋維持，只有 P。
//   2 = 極座標分解：誤差拆成徑向（同模式 1）與切向/相位（角度差乘半徑換成
//       弧長誤差），兩方向各自獨立增益。
//   3 = 受迫二階震盪（driven damped oscillator）：跟 0/1/2 完全不同的設計，
//       不疊加前饋，PID 全程只負責把球穩定在固定圓心，旋轉完全由疊加在輸出
//       上的開迴路驅動向量 A·(cosωt, sinωt) 產生。
//
// 模式 1/2（極座標）比模式 0（卡式）更難控：(a) atan2 在圓心是座標奇異點，
// 球越靠近圓心，位置噪訊換算成角度誤差被放大（ORBIT_CENTER_DEADBAND_MM 是
// 繞開這個問題的補丁，卡式座標沒有這種奇異點）；(b) 真實極座標動力學有離心
// /科氏耦合項（r''-rθ'²=a_r、rθ''+2r'θ'=a_θ），徑向/切向不是獨立的 1D 系
// 統，但控制律把它們當獨立系統各自做 P/D，只在當前半徑=目標半徑這個操作點
// 附近線性化；(c) 模式 2 切向只有 Kp、沒有 Kd，阻尼不足；(d) 整套控制律是
// 另外獨立設計的，沒有繼承模式 0 已驗證過的穩定性。模式 0 完全重用既有的
// BalanceController，把「追一個繞圈的目標點」化簡成「追蹤已知函式的移動參
// 考點」，誤差留在固定的 x/y 基底，動力學維持線性時不變，不會有上述問題，
// 代價是目標轉動快時 P 項天生需要前饋補償穩態相位滯後。
//
// 模式 3 的物理模型：小角度下 a = gEff·θ（gEff = ORBIT_FF_GRAVITY_SCALE·g，
// 跟前饋同一個薄殼滾動因子）；PID 輸出 -kp·(x-center) - kd·x'（ki 在對稱運
// 動下平均誤差趨近 0，忽略）代入後，球在圓心附近的位移滿足標準受迫阻尼震盪
// 方程：自然頻率 ωn=sqrt(gEff·kp_rad)、阻尼 2ζωn=gEff·kd_rad，穩態振幅
// R = gEff·A_rad / sqrt((ωn²-ω²)² + (2ζωn·ω)²)（kp_rad/kd_rad 是 pid.kp/
// pid.kd 換算成弧度制）。main.cpp 即時用目前的 pid.kp/pid.kd 反解驅動角度
// A，改增益會自動更新。只有 ζ=(gEff·kd_rad)/(2ωn) < 1/√2（欠阻尼）時
// |X(ω)| 才會在 ω=ωn 附近出現共振峰；預設增益（kp=0.12,kd=0.06）算出來
// ζ≈0.88（過阻尼），沒有共振峰。這個模式真正的優勢不是共振，是驅動角度量
// 級：模式 0 的純前饋只補償向心加速度 ω²R，小半徑/長週期時會趨近 0（可能低
// 於伺服解析度 ~0.5°）；模式 3 是對抗閉迴路彈簧項 kp·R，同量級於「靜止偏移
// R」所需傾角，即使沒有共振加成也明顯大於純前饋。以上為 host 端對線性模型
// 的數值積分驗證，2026-12-04 實機測試（半徑 15mm/週期 3s/預設增益）顯示實
// 際行為跟線性模型預測不符（半徑在 2~50mm 間大幅波動、未鎖相），代表這組參
// 數下球的位移/速度已經大到讓小角度線性假設失效，目前不能視為已驗證可用。
//
// 模式 0/1/2 都疊加同一份前饋（q 第 4 個參數可設 0 關閉，present 時才加）；
// 模式 3 不套用這套前饋，見上方說明。
static constexpr int ORBIT_FEEDBACK_MODE_DEFAULT = 0;

// 模式 1/2 的徑向增益、模式 2 的切向增益（度/mm，可由 q 指令第 5、6 個參數
// 覆寫）。兩個方向跟 pid.kp 分開調（球持續繞圈帶著動量，需要的修正力比
// 「靜止點收斂」大得多）。
static constexpr float ORBIT_RADIAL_KP_DEFAULT = PID_KP;
static constexpr float ORBIT_TANGENT_KP_DEFAULT = PID_KP;

// 模式 1/2 徑向的阻尼（度/(mm/s)，可由 q 指令第 7 個參數覆寫）。徑向這條軸
// 跟 MODE_BALL 一樣是「傾角 -> 加速度」的雙重積分系統，純 P 沒有阻尼只會
// 震盪/過衝（實測調大 Kp 反而更快飛出視野，證實問題是缺阻尼）。
static constexpr float ORBIT_RADIAL_KD_DEFAULT = PID_KD;

// 球到圓心距離小於這個值時暫停模式 1/2 的修正、只留前饋：角度量測誤差
// ≈ atan(位置噪訊/距離)，距離越小誤差越大，接近圓心時修正反而把噪訊灌進
// 輸出。
static constexpr float ORBIT_CENTER_DEADBAND_MM = 5.0f;
