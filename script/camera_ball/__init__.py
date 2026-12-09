"""720p30fps 鏡頭的球位置估測（二值化找形心），取代/輔助 VL53L7CX 的球位置。

跟 lib/BallPositionEstimator（ToF 強度區塊峰值）是完全不同的演算法基礎：這裡
假設球在畫面中對比度夠高，直接灰階二值化後找最大的合格輪廓，用影像矩算形心。

用法（在 script/ 目錄下）：
    python -m camera_ball --calibrate      # 第一次使用先校正
    python -m camera_ball                  # 之後直接開始追蹤並送給韌體

韌體那端用 include/Config.h 新增的 i / e 指令接收（src/main.cpp 的
BallSource）：
    i cam        切到鏡頭來源（i ir 切回紅外線陣列）
    e x y        推送一筆偵測到的球位置（平台座標 mm）
    e none       這一幀沒偵測到球

一次只能有一個程式佔用序列埠：測試鏡頭追蹤時請先關閉 heatmap.py（或反之）。
"""
