"""目標顏色（色相）設定的存檔/讀檔。

跟 calibration.py 的像素→mm 幾何校正是兩件獨立的事：這裡只決定「畫面中哪些
像素算是球」，不管算出來的像素座標要怎麼換成平台座標。分開存檔也方便只重新
挑顏色（換了一顆球、光源變了）而不必重做一次幾何校正，反之亦然。
"""

from __future__ import annotations

import json
import os

DEFAULT_PATH = os.path.join(os.path.dirname(__file__), "color.json")


class ColorProfile:
    """色相中心 + 容許範圍 + 飽和度/明度下限，見 tracker.BallTracker.binarize()。"""

    def __init__(
        self,
        hue: int | None = None,
        hue_tolerance: int = 12,
        sat_min: int = 80,
        val_min: int = 60,
    ):
        self.hue = hue
        self.hue_tolerance = hue_tolerance
        self.sat_min = sat_min
        self.val_min = val_min

    @property
    def is_set(self) -> bool:
        return self.hue is not None

    def save(self, path: str = DEFAULT_PATH) -> None:
        with open(path, "w", encoding="utf-8") as f:
            json.dump(
                {
                    "hue": self.hue,
                    "hue_tolerance": self.hue_tolerance,
                    "sat_min": self.sat_min,
                    "val_min": self.val_min,
                },
                f,
                indent=2,
            )

    @classmethod
    def load(cls, path: str = DEFAULT_PATH) -> ColorProfile:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        return cls(data["hue"], data["hue_tolerance"], data["sat_min"], data["val_min"])

    @classmethod
    def try_load(cls, path: str = DEFAULT_PATH) -> ColorProfile:
        """載入失敗（檔案不存在、格式錯誤）時回傳一個尚未設定顏色的空物件。"""
        if os.path.exists(path):
            try:
                return cls.load(path)
            except (OSError, ValueError, KeyError, json.JSONDecodeError):
                pass
        return cls()
