#ifndef BALL_POSITION_ESTIMATOR_H
#define BALL_POSITION_ESTIMATOR_H

#include "Config.h"

struct BallEstimate {
    bool valid = false;   // false 表示這一幀找不到球（連通區塊 < MIN_ZONES，
                          // 或完全沒有過門檻的區域）。
    float gridX = -1.0f;  // 球中心的格點座標（可為小數），原點在格點 (0, 0)。
    float gridY = -1.0f;
    float distMm = 0.0f;  // 球附近的加權平均距離。
    float xMm = 0.0f;     // 以視野中心為原點，+x 向右、+y 向下。
    float yMm = 0.0f;
    // 最大連通區塊大小（過門檻的格數），即使 valid 為 false 也會填
    // （0 = 完全沒有過門檻的區域），gridX/gridY/distMm/xMm/yMm 也都已算好
    // （bestSize>=1 時），供呼叫端自行決定要不要採用這個候選位置——見
    // main.cpp 的軌跡連續性判斷（BALL_TRACK_CONTINUITY_RADIUS_MM）。
    int bestSize = 0;
};

class BallPositionEstimator {
public:
    // grid_strength 與 grid_dist 為各區域的訊號強度與距離 (mm)，無效區域為 0。
    // overrideMinPeak 為 true 時用 minPeakOverride 取代一般模式依解析度選
    // 的 BALL_MIN_PEAK_LOG10_4X4/8X8（見 j 模式的 BOUNCE_BALL_MIN_PEAK_*）。
    BallEstimate estimate(
        const float grid_strength[MAX_GRID_SIZE][MAX_GRID_SIZE],
        const float grid_dist[MAX_GRID_SIZE][MAX_GRID_SIZE],
        int current_grid_size, int valid_zone_count,
        bool overrideMinPeak = false, float minPeakOverride = 0.0f) const;

    // 格點座標轉成距離 distMm 處、以視野中心為原點的水平位置 (mm)。
    static float gridToMm(float gridCoord, int current_grid_size, float distMm);
};

#endif
