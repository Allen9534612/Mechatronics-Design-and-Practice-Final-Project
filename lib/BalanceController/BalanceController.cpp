#include "BalanceController.h"

void BalanceController::reset() {
    integX = integY = 0;
    lastX = lastY = 0;
    dX = dY = 0;
    outX = outY = 0;
    hasLast = false;
}

void BalanceController::update(bool ballPresent, float x, float y,
                               float targetX, float targetY, float dt,
                               bool newSample, float measDt, float maxTilt,
                               float& thetaDeg, float& phiDeg) {
    dt = constrain(dt, 0.005f, 0.1f);

    if (!ballPresent) {
        integX = integY = 0;
        hasLast = false;
        outX *= 0.9f;
        outY *= 0.9f;
        toSpherical(outX, outY, maxTilt, thetaDeg, phiDeg);
        return;
    }

    float errX = x - targetX;
    float errY = y - targetY;

    // 微分取量測值的變化，避免改目標點時輸出暴衝；只在真的拿到新一幀時才重算
    // （用該幀跟上一幀的真實時間差 measDt），不是每個控制 tick 都算——感測器
    // 幀率跟控制週期不同步時，沒有新幀的 tick 會讓 x==lastX，若仍用控制週期
    // 當 dt 會先把微分拉成 0、下一幀又用過短的 dt 把累積位移放大，形成跟兩個
    // 時脈差頻同步的週期性震盪。newSample 為 false 時維持上次的微分值即可。
    if (newSample) {
        if (hasLast) {
            float mdt = constrain(measDt, 0.005f, 0.1f);
            float rawDX = (x - lastX) / mdt;
            float rawDY = (y - lastY) / mdt;
            dX = dAlpha * rawDX + (1 - dAlpha) * dX;
            dY = dAlpha * rawDY + (1 - dAlpha) * dY;
        } else {
            dX = dY = 0;
        }
        lastX = x;
        lastY = y;
        hasLast = true;
    }

    // 輸出飽和時停止累積積分，避免 windup。
    bool saturated = sqrt(outX * outX + outY * outY) >= maxTilt;
    if (!saturated && ki > 0) {
        integX += errX * dt;
        integY += errY * dt;
        float lim = integralLimit / ki;
        integX = constrain(integX, -lim, lim);
        integY = constrain(integY, -lim, lim);
    }

    // 平台要往球偏離的反方向傾，所以取負號。
    float uX = kp * errX + ki * integX + kd * dX;
    float uY = kp * errY + ki * integY + kd * dY;

    outX = outputAlpha * (-uX) + (1 - outputAlpha) * outX;
    outY = outputAlpha * (-uY) + (1 - outputAlpha) * outY;

    toSpherical(outX, outY, maxTilt, thetaDeg, phiDeg);
}

void BalanceController::toSpherical(float tx, float ty, float maxTilt,
                                    float& thetaDeg, float& phiDeg) {
    float mag = sqrt(tx * tx + ty * ty);
    thetaDeg = min(mag, maxTilt);
    if (mag < 1e-4f) {
        phiDeg = 0;
        return;
    }
    phiDeg = degrees(atan2(ty, tx));
    if (phiDeg < 0) phiDeg += 360.0f;
}