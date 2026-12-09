"""靠球的已知直徑（視覺大小）推算深度，取代 calibration.py 的多點透視校正
——只需要 1 個參考點，換來精確度變差，是 calibration.Calibration（homography）
以外的另一種選擇，兩者都存在、由 __main__.py 的 --calibration-method 選。

原理是針孔相機的相似三角形關係：

    focal_px = 已知距離下量到的直徑(px) * 已知距離(mm) / 真實直徑(mm)
    深度(mm) = focal_px * 真實直徑(mm) / 目前偵測到的直徑(px)
    平台座標(mm) = (目前像素位置 − 校正時記錄的像素原點) * 深度 / focal_px

**假設鏡頭垂直架在平台正上方、光軸對準平台中心、鏡頭本身沒有明顯的桶狀/枕
狀畸變**——跟 calibration.Calibration 不同，那邊用多點 homography 完全不管
鏡頭角度/畸變，這裡的簡化版沒有這個優點，鏡頭安裝角度沒有完全垂直、或偵測
到的球輪廓大小有雜訊，都會直接變成深度誤差（進而讓 x/y 也跟著錯，因為兩者
都是用同一個深度換算出來的）。球的真實直徑必須量準（標準乒乓球約 40mm，但
實際商品常有 ±1mm 等級的誤差，直徑誤差會線性反映到深度誤差）。

x/y 方向的正負號、旋轉只能用這一個參考點內建的假設（不翻轉、不旋轉），實際
方向是否符合平台慣例（跟 g/t 指令同一套，盤面中心為原點）需要上機移動球來
確認，不對的話用 `rotation_deg`/`flip_x`/`flip_y` 調整——跟 ToF 那邊的
SENSOR_ROTATION_DEG/SENSOR_FLIP_X/Y 是類似的事後校正手段，不是從校正過程
自動推出來的。
"""

from __future__ import annotations

import json
import math
import os

from .tracker import Detection

DEFAULT_PATH = os.path.join(os.path.dirname(__file__), "depth_calibration.json")


class DepthCalibration:
    """封裝「球的視覺直徑 → 深度 → 平台座標」換算所需的參數。"""

    def __init__(
        self,
        focal_px: float | None = None,
        ball_diameter_mm: float = 40.0,
        origin_px: tuple[float, float] = (0.0, 0.0),
        rotation_deg: float = 0.0,
        flip_x: bool = False,
        flip_y: bool = False,
        reference_distance_mm: float | None = None,
    ):
        self.focal_px = focal_px
        self.ball_diameter_mm = ball_diameter_mm
        self.origin_px = origin_px
        self.rotation_deg = rotation_deg
        self.flip_x = flip_x
        self.flip_y = flip_y
        # 校正當下量到的那個距離，當成「平台表面」的深度基準——畫目標點
        # （PID 的固定目標、繞圈的瞬時目標）這種理論座標時，沒有實際偵測到
        # 的球可以量視覺直徑反推深度，只能假設目標跟球一樣躺在平台表面，用
        # 這個校正時記住的距離當深度，見 to_pixel()。舊版（這個欄位加入前）
        # 存的校正檔沒有這個值，to_pixel() 會直接丟例外要求重新校正。
        self.reference_distance_mm = reference_distance_mm

    @property
    def calibrated(self) -> bool:
        return self.focal_px is not None

    @classmethod
    def from_reference(
        cls,
        diameter_px: float,
        distance_mm: float,
        origin_px: tuple[float, float],
        ball_diameter_mm: float = 40.0,
        rotation_deg: float = 0.0,
        flip_x: bool = False,
        flip_y: bool = False,
    ) -> DepthCalibration:
        """用一次「已知距離下量到的球直徑」反推相機焦距（像素單位）。"""
        if diameter_px <= 0:
            raise ValueError("球的視覺直徑必須大於 0")
        if distance_mm <= 0:
            raise ValueError("參考距離必須大於 0")
        focal_px = diameter_px * distance_mm / ball_diameter_mm
        return cls(
            focal_px,
            ball_diameter_mm,
            origin_px,
            rotation_deg,
            flip_x,
            flip_y,
            reference_distance_mm=distance_mm,
        )

    def to_platform_mm(self, det: Detection) -> tuple[float, float]:
        if self.focal_px is None:
            raise RuntimeError("尚未校正，請先執行 --calibrate-depth 或指定校正檔")
        diameter_px = det.radius * 2.0
        if diameter_px <= 0:
            raise RuntimeError("偵測到的球直徑為 0，無法換算深度")
        depth_mm = self.focal_px * self.ball_diameter_mm / diameter_px
        dx_px = det.px - self.origin_px[0]
        dy_px = det.py - self.origin_px[1]
        x_mm = dx_px * depth_mm / self.focal_px
        y_mm = dy_px * depth_mm / self.focal_px
        if self.flip_x:
            x_mm = -x_mm
        if self.flip_y:
            y_mm = -y_mm
        r = math.radians(self.rotation_deg)
        rx = x_mm * math.cos(r) - y_mm * math.sin(r)
        ry = x_mm * math.sin(r) + y_mm * math.cos(r)
        return rx, ry

    def to_pixel(self, x_mm: float, y_mm: float) -> tuple[float, float]:
        """`to_platform_mm()` 的反方向：把一個理論上的平台 mm 座標（PID 的固
        定目標、繞圈的瞬時目標，不是實際偵測到的球）換算回像素座標，給預覽
        視窗畫目標點用。

        跟偵測到的球不同，理論目標點沒有自己的視覺直徑可以反推深度，只能
        假設它跟校正時的球一樣躺在平台表面，用 `reference_distance_mm`
        （校正當下記錄的那個距離）當深度——這個假設在球離開校正高度時
        （例如彈跳）會有誤差，但 PID 固定目標/繞圈目標本來就定義在平台
        表面，符合這個假設。
        """
        if self.focal_px is None:
            raise RuntimeError("尚未校正，請先執行 --calibrate-depth 或指定校正檔")
        if self.reference_distance_mm is None:
            raise RuntimeError(
                "這份校正檔沒有記錄參考距離（舊版校正檔），無法換算目標點像"
                "素位置，請重新執行一次深度校正"
            )
        r = math.radians(-self.rotation_deg)
        x_mm, y_mm = (
            x_mm * math.cos(r) - y_mm * math.sin(r),
            x_mm * math.sin(r) + y_mm * math.cos(r),
        )
        if self.flip_x:
            x_mm = -x_mm
        if self.flip_y:
            y_mm = -y_mm
        dx_px = x_mm * self.focal_px / self.reference_distance_mm
        dy_px = y_mm * self.focal_px / self.reference_distance_mm
        return dx_px + self.origin_px[0], dy_px + self.origin_px[1]

    def save(self, path: str = DEFAULT_PATH) -> None:
        assert self.focal_px is not None
        with open(path, "w", encoding="utf-8") as f:
            json.dump(
                {
                    "focal_px": self.focal_px,
                    "ball_diameter_mm": self.ball_diameter_mm,
                    "origin_px": list(self.origin_px),
                    "rotation_deg": self.rotation_deg,
                    "flip_x": self.flip_x,
                    "flip_y": self.flip_y,
                    "reference_distance_mm": self.reference_distance_mm,
                },
                f,
                indent=2,
            )

    @classmethod
    def load(cls, path: str = DEFAULT_PATH) -> DepthCalibration:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        return cls(
            data["focal_px"],
            data["ball_diameter_mm"],
            tuple(data["origin_px"]),
            data["rotation_deg"],
            data["flip_x"],
            data["flip_y"],
            reference_distance_mm=data.get("reference_distance_mm"),
        )

    @classmethod
    def try_load(cls, path: str = DEFAULT_PATH) -> DepthCalibration:
        """載入失敗（檔案不存在、格式錯誤）時回傳一個尚未校正的空物件。"""
        if os.path.exists(path):
            try:
                return cls.load(path)
            except (OSError, ValueError, KeyError, json.JSONDecodeError):
                pass
        return cls(None)
