#ifndef BALANCE_CONTROLLER_H
#define BALANCE_CONTROLLER_H

#include <Arduino.h>
#include <math.h>

#include "Config.h"

// 球位置 PID。輸入球位置 (mm)，輸出平台傾角 theta 與傾斜方向 phi (度)。
// phi 的定義與 PlatformKinematics::solveSpherical() 相同：平台往 phi 方向那一
// 側下傾。球在 +X 時要抬高 +X 側，即往 -X 傾，phi = 180。
class BalanceController {
public:
    float kp = PID_KP;  // 度/mm
    float ki = PID_KI;  // 度/(mm*s)
    float kd = PID_KD;  // 度/(mm/s)

    float outputAlpha = PID_OUTPUT_ALPHA;
    float dAlpha = PID_D_ALPHA;
    float integralLimit = PID_INTEGRAL_LIMIT_DEG;

    void reset();

    // ballPresent 為 false 時清除積分，輸出逐漸歸零。
    //
    // dt：控制迴圈間隔，只用於積分項（zero-order hold 誤差，延遲一幀內可
    //     忽略）。
    //
    // newSample：這次呼叫的 x/y 是否為感測器真正給出的新一幀（非同一幀
    //     重複）。
    //
    // measDt：newSample 為 true 時，這一幀跟「上一次 newSample」之間的真實
    //     時間差——微分項必須用它，不能用 dt。感測器更新頻率跟控制迴圈頻率
    //     不同步（例如 4x4 的 60Hz vs 控制迴圈的 50Hz）時，若微分仍用固定
    //     的控制週期當 dt，會因為兩個時脈的差頻（beat frequency）週期性讀
    //     到同一幀（這一拍微分算成 0）又在下一拍把累積的位移除以過短的 dt
    //     （放大），造成跟差頻同週期的微分震盪。newSample 為 false 時維持
    //     上次的微分值（不重算、不往 0 衰減），避免這個問題。
    void update(bool ballPresent, float x, float y, float targetX,
                float targetY, float dt, bool newSample, float measDt,
                float maxTilt, float& thetaDeg, float& phiDeg);

    float integralX() const { return integX; }
    float integralY() const { return integY; }

private:
    float integX = 0, integY = 0;
    float lastX = 0, lastY = 0;
    float dX = 0, dY = 0;
    float outX = 0, outY = 0;
    bool hasLast = false;

    static void toSpherical(float tx, float ty, float maxTilt, float& thetaDeg,
                            float& phiDeg);
};

#endif
