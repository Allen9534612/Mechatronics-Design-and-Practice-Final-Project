"""預覽疊圖共用工具：標註目前偵測＋最近一段時間的球位置軌跡（trail）。

`__main__.py`（獨立 CLI 的三視窗預覽）與 `worker.py`（整合進 heatmap.py 的背景
執行緒版本）共用同一份邏輯，軌跡同時畫在原始畫面與二值化遮罩上，不只是標註
後的畫面，這樣才看得出偵測「隨時間」有沒有跳動或漂移。
"""

from __future__ import annotations

import time
from collections import deque

import cv2
import numpy as np

from .tracker import Detection


class Trail:
    """最近 trail_seconds 秒內偵測到的球像素位置，供畫漸層軌跡用。"""

    def __init__(self, trail_seconds: float = 2.0):
        self.trail_seconds = trail_seconds
        self._points: deque[tuple[float, float, float]] = deque()  # (t, px, py)

    def push(self, det: Detection) -> None:
        """記錄這一幀的偵測結果（沒偵測到球時不記錄，軌跡會自然斷開）並清掉
        超過 trail_seconds 的舊點。trail_seconds <= 0 表示關閉軌跡，不記錄。"""
        if self.trail_seconds <= 0:
            return
        now = time.time()
        if det.present:
            self._points.append((now, det.px, det.py))
        while self._points and now - self._points[0][0] > self.trail_seconds:
            self._points.popleft()

    def draw(self, img: np.ndarray) -> None:
        """把軌跡畫在 img 上（原地修改）。愈新的線段愈粗、愈偏綠；愈舊愈細、
        愈偏藍，到 trail_seconds 時完全透明（不畫）。"""
        if self.trail_seconds <= 0:
            return
        now = time.time()
        pts = list(self._points)
        for i in range(1, len(pts)):
            _, x0, y0 = pts[i - 1]
            t1, x1, y1 = pts[i]
            age = now - t1
            alpha = 1.0 - age / self.trail_seconds
            if alpha <= 0.0:
                continue
            col = (int(255 * (1 - alpha)), int(255 * alpha), 0)  # 舊藍 -> 新綠
            thick = max(1, round(3 * alpha))
            cv2.line(img, (int(x0), int(y0)), (int(x1), int(y1)), col, thick)


def draw_annotated(
    frame: np.ndarray, det: Detection, text: str, trail: Trail | None = None
) -> np.ndarray:
    """回傳一張疊了軌跡＋目前偵測圈/十字＋文字說明的畫面副本（不動原圖）。"""
    vis = frame.copy()
    if trail is not None:
        trail.draw(vis)
    if det.present:
        cv2.circle(
            vis, (int(det.px), int(det.py)), max(int(det.radius), 2), (0, 255, 0), 2
        )
        cv2.circle(vis, (int(det.px), int(det.py)), 4, (0, 0, 255), -1)
    if text:
        cv2.putText(
            vis, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2
        )
    return vis


def mask_to_bgr_with_trail(mask: np.ndarray, trail: Trail | None = None) -> np.ndarray:
    """把單通道遮罩轉成 BGR（才能畫彩色軌跡）並疊上軌跡，回傳副本。"""
    vis = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
    if trail is not None:
        trail.draw(vis)
    return vis


# 跟 heatmap.py 的 TARGET_COLOR（RGB 217,90,255）同一個顏色，鏡頭視窗跟 ToF
# 熱圖都用它代表「目標點」（PID 的固定目標、繞圈的瞬時目標），不是偵測到的
# 球本身（球的偵測圈另外用綠色，見 draw_annotated()），避免兩者混淆。
TARGET_COLOR = (255, 90, 217)  # BGR


def draw_target(img: np.ndarray, px: float, py: float, radius: int = 10) -> None:
    """在 img 上畫一個目標點十字（原地修改）。畫在畫面外（例如目標點超出鏡頭
    視野）時 cv2 會自動裁切，不用額外判斷邊界。"""
    x, y = round(px), round(py)
    cv2.circle(img, (x, y), radius, TARGET_COLOR, 2)
    cv2.line(img, (x - radius, y), (x + radius, y), TARGET_COLOR, 1)
    cv2.line(img, (x, y - radius), (x, y + radius), TARGET_COLOR, 1)
