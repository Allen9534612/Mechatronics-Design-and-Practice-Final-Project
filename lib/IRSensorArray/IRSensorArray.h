#ifndef IR_SENSOR_ARRAY_H
#define IR_SENSOR_ARRAY_H

#include <Arduino.h>
#include <Wire.h>
#include <vl53l7cx_class.h>

#include "Config.h"

// VL53L7CX 多區域 ToF 感測器，支援 4x4 與 8x8 解析度。
class IRSensorArray {
public:
    int current_grid_size = TOF_DEFAULT_GRID_SIZE;
    // 找不到裝置/初始化失敗時為 false；changeResolution()/readData() 在這時
    // 是安全的 no-op（不會碰還沒初始化好的 sensor 物件）。main.cpp 應該在
    // begin() 回傳 false 時自行決定後續行為（例如改用鏡頭當球位置來源），
    // 不要假設感測器一定存在。
    bool ready = false;

    IRSensorArray();

    // 初始化感測器並開始量測，回傳是否成功。失敗時只印訊息、不會卡住（呼叫
    // 端必須自己檢查回傳值，決定要不要繼續用這顆感測器）。
    bool begin();

    void changeResolution(int new_size);

    // 依目前平台高度 (mm) 平移距離篩選的上下限，見 Config.h 的
    // TOF_FILTER_MIN/MAX_DISTANCE 註解。感測器不存在時仍可呼叫（純算術，不
    // 碰硬體），方便呼叫端不用額外判斷。
    void setHeight(float heightMm);

    // 有新畫面時回傳 true，並填入各區域的訊號強度與距離 (mm)；沒有通過篩選
    // 的區域為 0。ready 為 false 時固定回傳 false。
    bool readData(float grid_strength[MAX_GRID_SIZE][MAX_GRID_SIZE],
                  float grid_dist[MAX_GRID_SIZE][MAX_GRID_SIZE],
                  int& valid_zone_count);

private:
    VL53L7CX sensor;
    VL53L7CX_ResultsData results;
    float minDistanceMm = TOF_FILTER_MIN_DISTANCE;
    float maxDistanceMm = TOF_FILTER_MAX_DISTANCE;
    // 印出失敗訊息並回傳 false，取代原本會無限迴圈卡死的 halt()。
    bool fail(const char* msg, int status);
};

#endif
