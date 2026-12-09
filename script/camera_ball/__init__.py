"""720p30fps 鏡頭的球位置估測（色彩二值化找形心），取代/輔助 VL53L7CX 的球位置。

跟 lib/BallPositionEstimator（ToF 強度區塊峰值）是完全不同的演算法基礎：這裡
依色相（hue）+ 飽和度/明度下限二值化找最大的合格輪廓，用影像矩算形心——比純
灰階亮度門檻更不怕背景明暗不均（只要球本身飽和度夠高，背景再亮也不會被誤判，
前提是背景偏灰階）。

用法（在 script/ 目錄下）：
    python -m camera_ball --pick-color --calibrate   # 第一次使用先選色、再校正
    python -m camera_ball                            # 之後直接開始追蹤並送給韌體

追蹤/校正時會開三個預覽視窗：camera_ball raw（原始畫面）、camera_ball mask
（色相二值化後的遮罩）、camera_ball annotated（標註出算出的球位置）。

韌體那端用 include/Config.h 新增的 i / e 指令接收（src/main.cpp 的
BallSource）：
    i cam        切到鏡頭來源（i ir 切回紅外線陣列）
    e x y        推送一筆偵測到的球位置（平台座標 mm）
    e none       這一幀沒偵測到球

一次只能有一個程式佔用序列埠：測試鏡頭追蹤時請先關閉 heatmap.py（或反之）。
"""
