"""攝影機擷取與二值化球心偵測。

720p30fps 的 USB 攝影機預設（YUYV）常常被驅動限制在 10fps，必須明確指定
MJPG 編碼才能拿到真正的 30fps（已用這台 dev 機器的 Microdia 鏡頭實測確認：
YUYV 下 cv2 回報 10fps，改 MJPG 後實測 60 幀跑 2.00 秒、穩定 30.0 fps）。
"""

from __future__ import annotations

import glob
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Detection:
    """一幀的偵測結果。像素座標系原點在畫面左上角，x 向右、y 向下。"""

    present: bool
    px: float = 0.0
    py: float = 0.0
    radius: float = 0.0  # 最小外接圓半徑（像素），只供預覽與面積合理性檢查
    area: float = 0.0  # 輪廓面積（像素^2）


class BallTracker:
    """開啟攝影機、對每一幀做二值化並找出最大的合格輪廓當作球。"""

    def __init__(
        self,
        device: str,
        width: int = 1280,
        height: int = 720,
        fps: int = 30,
        threshold: int | None = None,
        invert: bool = False,
        min_area: float = 50.0,
        max_area: float = 200000.0,
    ):
        self.device = device
        self.width, self.height, self.fps = width, height, fps
        # threshold 為 None 時用 Otsu 自動門檻；invert=True 給「球比背景暗」
        # 的情況用（預設假設球比背景亮）。
        self.threshold = threshold
        self.invert = invert
        self.min_area = min_area
        self.max_area = max_area
        self.cap: cv2.VideoCapture | None = None

    def open(self) -> BallTracker:
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        # 必須在設定解析度之前指定 MJPG，否則驅動可能維持預設的 YUYV（見上方
        # 模組說明的實測結果），拿到的 fps 會被砍到 1/3。
        # VideoWriter_fourcc 存在於實際的 cv2 模組，但這個版本的 stub 沒宣告
        # （attr-defined 是 stub 缺漏，不是真的呼叫不到）。
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))  # type: ignore[attr-defined]
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        if not cap.isOpened():
            raise RuntimeError(f"無法開啟鏡頭：{self.device}")
        self.cap = cap
        return self

    def close(self) -> None:
        if self.cap is not None:
            self.cap.release()
            self.cap = None

    def read_frame(self):
        """回傳 (ok, frame)，frame 為 BGR 影像。"""
        if self.cap is None:
            raise RuntimeError("鏡頭尚未開啟，請先呼叫 open()")
        return self.cap.read()

    def binarize(self, frame: np.ndarray):
        """灰階 + 二值化 + 簡單去雜訊，回傳 (mask, 輪廓列表)。"""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5, 5), 0)
        flag = cv2.THRESH_BINARY_INV if self.invert else cv2.THRESH_BINARY
        if self.threshold is None:
            flag |= cv2.THRESH_OTSU
            thresh_value = 0
        else:
            thresh_value = self.threshold
        _, mask = cv2.threshold(gray, thresh_value, 255, flag)
        # 開運算去掉單一雜訊像素，避免被當成一堆小輪廓拖慢 findContours。
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        return mask, contours

    def detect(self, frame: np.ndarray) -> tuple[Detection, np.ndarray]:
        """二值化後取面積最大的合格輪廓當作球，回傳 (Detection, mask)。"""
        mask, contours = self.binarize(frame)
        best = None
        best_area = 0.0
        for c in contours:
            area = cv2.contourArea(c)
            if area < self.min_area or area > self.max_area:
                continue
            if area > best_area:
                best_area = area
                best = c
        if best is None:
            return Detection(present=False), mask

        (cx, cy), radius = cv2.minEnclosingCircle(best)
        # 形心（影像矩）而非外接圓圓心：球的二值化輪廓不是完美圓形時（光斑、
        # 部分遮擋）形心比較穩定，外接圓半徑只拿來估計大小與畫預覽圈。
        m = cv2.moments(best)
        if m["m00"] > 1e-6:
            cx = m["m10"] / m["m00"]
            cy = m["m01"] / m["m00"]
        return (
            Detection(present=True, px=cx, py=cy, radius=radius, area=best_area),
            mask,
        )


def list_devices() -> None:
    """列出 /dev/video* 裡實際能開啟的裝置，方便挑選 --device。"""
    devices = sorted(glob.glob("/dev/video*"))
    if not devices:
        print("找不到任何 /dev/video* 裝置")
        return
    for dev in devices:
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if cap.isOpened():
            w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            print(
                f"{dev}\t可開啟（預設回報 {w}x{h}，實際需求再用 --width/--height/--fps 設定）"
            )
        else:
            print(f"{dev}\t開啟失敗")
        cap.release()
