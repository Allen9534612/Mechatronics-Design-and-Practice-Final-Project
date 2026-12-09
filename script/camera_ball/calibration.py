"""像素座標 → 平台座標（mm）的透視校正（homography）。

跟韌體 sensorToPlatform() 的旋轉/翻轉（給 ToF 感測器座標用）不是同一層：鏡頭
是完全獨立的感測器，架設角度、畫面方向都與 ToF 無關，所以這裡用通用的透視
變換直接算像素→平台 mm，校正完成後韌體端直接把收到的 e x y 當平台座標使用
（main.cpp 不再對鏡頭來源套用 Config.h 的 SENSOR_ROTATION/FLIP）。

平台座標的原點與方向比照既有慣例：盤面中心為 (0, 0)，跟 g/t 指令與
BALANCE_TARGET_X/Y 用的同一套座標系一致，校正時輸入的 mm 座標要用這個慣例。
"""

from __future__ import annotations

import json
import os

import cv2
import numpy as np

from .tracker import Detection

DEFAULT_PATH = os.path.join(os.path.dirname(__file__), "calibration.json")


class Calibration:
    """封裝一個像素→平台 mm 的 3x3 透視變換矩陣。

    `to_platform_mm()` 吃一個 `Detection`（只用 px/py，忽略 radius）而不是
    裸的 px/py 數字，是為了跟 `depth_calibration.DepthCalibration`（需要
    radius 換算深度）共用同一個呼叫介面，`__main__.py`/`worker.py` 才能用
    同一行 `calib.to_platform_mm(det)` 處理兩種校正方式，不必各自判斷型別。
    """

    def __init__(self, homography: np.ndarray | None = None):
        self.h = homography

    @property
    def calibrated(self) -> bool:
        return self.h is not None

    def to_platform_mm(self, det: Detection) -> tuple[float, float]:
        if self.h is None:
            raise RuntimeError("尚未校正，請先執行 --calibrate 或指定校正檔")
        pt = np.array([[[det.px, det.py]]], dtype=np.float64)
        out = cv2.perspectiveTransform(pt, self.h)
        return float(out[0, 0, 0]), float(out[0, 0, 1])

    def to_pixel(self, x_mm: float, y_mm: float) -> tuple[float, float]:
        """`to_platform_mm()` 的反方向：平台 mm 換算回像素座標，給預覽視窗畫
        目標點（PID 的固定目標、繞圈的瞬時目標）用——這兩個都只是理論座標，
        沒有實際偵測到的物件，不會經過 `to_platform_mm()` 那條路徑。"""
        if self.h is None:
            raise RuntimeError("尚未校正，請先執行 --calibrate 或指定校正檔")
        pt = np.array([[[x_mm, y_mm]]], dtype=np.float64)
        out = cv2.perspectiveTransform(pt, np.linalg.inv(self.h))
        return float(out[0, 0, 0]), float(out[0, 0, 1])

    @classmethod
    def from_points(
        cls,
        pixel_pts: list[tuple[float, float]],
        platform_pts: list[tuple[float, float]],
    ) -> Calibration:
        """用 >=4 組 (像素座標, 平台 mm 座標) 對應點算透視變換。

        點數等於 4 時退化成精確解（跟 getPerspectiveTransform 等價）；多於 4
        組時 findHomography 會用最小平方法，多記幾組校正點能平均掉手動對位的
        誤差。
        """
        if len(pixel_pts) < 4 or len(platform_pts) < 4:
            raise ValueError("至少需要 4 組對應點才能算透視變換")
        src = np.array(pixel_pts, dtype=np.float64)
        dst = np.array(platform_pts, dtype=np.float64)
        h, _ = cv2.findHomography(src, dst, method=0)
        if h is None:
            raise ValueError("無法從這些對應點算出透視變換（點是否太接近共線？）")
        return cls(h)

    def save(self, path: str = DEFAULT_PATH) -> None:
        assert self.h is not None
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"homography": self.h.tolist()}, f, indent=2)

    @classmethod
    def load(cls, path: str = DEFAULT_PATH) -> Calibration:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        return cls(np.array(data["homography"], dtype=np.float64))

    @classmethod
    def try_load(cls, path: str = DEFAULT_PATH) -> Calibration:
        """載入失敗（檔案不存在、格式錯誤）時回傳一個尚未校正的空物件。"""
        if os.path.exists(path):
            try:
                return cls.load(path)
            except (OSError, ValueError, KeyError, json.JSONDecodeError):
                pass
        return cls(None)
