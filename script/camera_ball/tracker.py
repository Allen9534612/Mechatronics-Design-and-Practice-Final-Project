"""攝影機擷取與色彩二值化球心偵測。

改用色相（hue）+ 飽和度/明度下限做二值化，取代原本的灰階亮度門檻：單純比較
亮度在背景明暗不均時很容易誤判（實測：辦公室天花板的窗戶比測試用的黃色衛生
紙包還亮，Otsu 自動門檻會選到窗戶而不是目標物）。只要球本身有夠高的飽和度
（不是灰/白/黑），用色相辨識對背景亮度變化更穩健——背景就算很亮，只要偏灰階
（低飽和度）就不會被誤判成目標顏色。目標色相由 color.py 的 ColorProfile 設
定（互動點選或存檔讀取），不是這個檔案的責任。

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
    """開啟攝影機、依色相二值化並找出最大的合格輪廓當作球。"""

    def __init__(
        self,
        device: str,
        width: int = 1280,
        height: int = 720,
        fps: int = 30,
        hue: int | None = None,
        hue_tolerance: int = 12,
        sat_min: int = 80,
        val_min: int = 60,
        min_area: float = 50.0,
        max_area: float = 200000.0,
        disable_autofocus: bool = True,
        focus: int | None = None,
        disable_auto_exposure: bool = False,
        exposure: int | None = None,
        disable_auto_wb: bool = True,
    ):
        self.device = device
        self.width, self.height, self.fps = width, height, fps
        # hue 為 None 代表尚未校正顏色：binarize() 會丟例外，呼叫端要先用
        # set_color_from_bgr()（或 color.ColorProfile）設定一次。OpenCV 的
        # hue 範圍是 0~179（半圓，不是一般認知的 0~359）。
        self.hue = hue
        self.hue_tolerance = hue_tolerance
        self.sat_min = sat_min
        self.val_min = val_min
        self.min_area = min_area
        self.max_area = max_area
        # 自動對焦/白平衡預設關閉：對焦呼吸、色溫飄移對依賴固定色相的二值化
        # 是雜訊來源，固定追蹤裝置的場景下沒有理由讓它們開著。自動曝光則
        # 預設**保留開啟**——實測（這台 dev 機器的 Microdia 鏡頭，靜態場景
        # 60 幀）自動曝光下色相穩定（std 0.83 度，明度本身在正常調整範圍內
        # 浮動 std 10.6 不影響色相），但隨便指定一個手動曝光值反而容易選到
        # 跟目前光源不搭的值把畫面過曝/欠曝到色相完全失真（實測手動曝光值
        # 150 讓畫面整個死白、飽和度歸零、色相變成沒有意義的 0）——手動曝光
        # 值沒有通用解，因鏡頭/光源而異，預設讓自動曝光去處理反而更穩。真的
        # 需要固定曝光時，用 --exposure 指定經過實測的值並自行關閉。
        self.disable_autofocus = disable_autofocus
        self.focus = focus
        self.disable_auto_exposure = disable_auto_exposure
        self.exposure = exposure
        self.disable_auto_wb = disable_auto_wb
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
        self._apply_manual_controls()
        return self

    def _apply_manual_controls(self) -> None:
        """關閉自動對焦/曝光/白平衡，避免鏡頭自己調整造成畫面模糊或顏色飄移。

        這些控制項不是每顆鏡頭/驅動都支援（例如固定焦距的鏡頭本來就沒有自動
        對焦可關），set() 回傳 False 或讀回值沒變時只印警告，不當成致命錯
        誤——繼續用鏡頭自己的預設值。
        """
        assert self.cap is not None
        cap = self.cap

        if self.disable_autofocus:
            if not cap.set(cv2.CAP_PROP_AUTOFOCUS, 0):
                print("警告：這顆攝影機可能不支援關閉自動對焦（CAP_PROP_AUTOFOCUS）")
            if self.focus is not None:
                cap.set(cv2.CAP_PROP_FOCUS, self.focus)

        if self.disable_auto_exposure:
            # V4L2 的 auto exposure 慣例是 1=手動、3=光圈優先（自動），這台
            # 開發機器上實測（OpenCV 5.1.0 的 V4L2 backend）確認 1 有效；
            # 舊版 OpenCV/其他 backend 可能需要 0.25（手動）/0.75（自動）的
            # 浮點慣例，兩種都試，哪個有效由驅動決定。
            ok = cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
            if not ok:
                ok = cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
            if not ok:
                print(
                    "警告：這顆攝影機可能不支援關閉自動曝光（CAP_PROP_AUTO_EXPOSURE）"
                )
            if self.exposure is not None:
                cap.set(cv2.CAP_PROP_EXPOSURE, self.exposure)

        if self.disable_auto_wb and not cap.set(cv2.CAP_PROP_AUTO_WB, 0):
            print("警告：這顆攝影機可能不支援關閉自動白平衡（CAP_PROP_AUTO_WB）")

    def close(self) -> None:
        if self.cap is not None:
            self.cap.release()
            self.cap = None

    def read_frame(self):
        """回傳 (ok, frame)，frame 為 BGR 影像。"""
        if self.cap is None:
            raise RuntimeError("鏡頭尚未開啟，請先呼叫 open()")
        return self.cap.read()

    def set_color_from_bgr(self, bgr: tuple[int, int, int]) -> int:
        """從一個 BGR 樣本（例如使用者點在球上的一點）設定目標色相，回傳設定
        的 hue 值（0~179），方便呼叫端印出來確認。"""
        sample = np.array([[bgr]], dtype=np.uint8)
        hsv = cv2.cvtColor(sample, cv2.COLOR_BGR2HSV)[0][0]
        self.hue = int(hsv[0])
        return self.hue

    def binarize(self, frame: np.ndarray):
        """依色相二值化 + 簡單去雜訊/補洞，回傳 (mask, 輪廓列表)。"""
        if self.hue is None:
            raise RuntimeError("尚未設定目標顏色，請先做顏色校正（--pick-color）")
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        h = hsv[:, :, 0].astype(np.int16)
        s = hsv[:, :, 1]
        v = hsv[:, :, 2]
        # hue 是環狀座標（179 的下一個是 0，例如紅色常跨在兩端），用最短角
        # 距離判斷，否則紅色球會在 hue=0 附近被切成兩塊、各自面積不足。
        diff = np.abs(h - self.hue)
        diff = np.minimum(diff, 180 - diff)
        mask = (
            (diff <= self.hue_tolerance) & (s >= self.sat_min) & (v >= self.val_min)
        ).astype(np.uint8) * 255
        # 開運算去掉單一雜訊像素；閉運算補掉色塊內部因反光造成的小洞，避免
        # findContours 把一顆球切成好幾塊不合格的小輪廓。
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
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
