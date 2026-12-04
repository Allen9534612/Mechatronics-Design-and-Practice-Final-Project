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
    // 最大連通區塊的大小（過門檻的格數），即使 valid 為 false（沒達到
    // MIN_ZONES）也會填；0 表示完全沒有過門檻的區域。gridX/gridY/distMm/
    // xMm/yMm 在 bestSize>=1 時都已經算好（用跟 valid 時同一套次格點內插），
    // 呼叫端可以自行決定要不要在 valid=false 時也採用這個候選位置（例如
    // main.cpp 的軌跡連續性判斷：只有候選位置離最近信任的追蹤位置夠近才
    // 採用，見 BALL_TRACK_CONTINUITY_RADIUS_MM 的說明）。
    int bestSize = 0;
};

class BallPositionEstimator {
public:
    // grid_strength 與 grid_dist 為各區域的訊號強度與距離 (mm)，無效區域為 0。
    BallEstimate estimate(
        const float grid_strength[MAX_GRID_SIZE][MAX_GRID_SIZE],
        const float grid_dist[MAX_GRID_SIZE][MAX_GRID_SIZE],
        int current_grid_size, int valid_zone_count) const;

    // 格點座標轉成距離 distMm 處、以視野中心為原點的水平位置 (mm)。
    static float gridToMm(float gridCoord, int current_grid_size, float distMm);
};

#endif
