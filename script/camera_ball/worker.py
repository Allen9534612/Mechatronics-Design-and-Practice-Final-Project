"""背景執行緒版的鏡頭追蹤，給 heatmap.py 整合用。

跟 `__main__.py` 的獨立 CLI 最大的差異：這裡**不開序列埠**，偵測結果只寫進
執行緒安全的共享狀態，由呼叫端（heatmap.py 的主執行緒，已經有自己的
`SerialLink`）決定要不要、何時送 `e`/`i` 指令。這樣整個行程只會有一條序列埠
連線，不會跟獨立跑的 `camera_ball` CLI 搶序列埠——事實上兩者本來就不該同時
對同一顆 ESP32 送指令。

顏色/位置校正不在這裡做：請先用
`python -m camera_ball --pick-color --calibrate --dry-run`
（`--dry-run` 不開序列埠，可以跟 heatmap.py 同時執行）做一次性校正，存好
`color.json`/`calibration.json`，`CameraWorker` 啟動時會載入它們。
"""

from __future__ import annotations

import threading
from dataclasses import dataclass

import cv2
import numpy as np

from . import calibration, color, depth_calibration, viz
from .tracker import BallTracker, Detection


@dataclass
class CameraState:
    """`snapshot()` 回傳的一份快照，執行緒安全（複製值，不是共享參照）。"""

    present: bool = False  # 有偵測到球「且」已完成位置校正，可以送給韌體。
    x_mm: float = 0.0
    y_mm: float = 0.0
    detected: bool = False  # 有偵測到球（不論有沒有校正），供 UI 顯示用。
    px: float = 0.0
    py: float = 0.0
    calibrated: bool = False
    color_set: bool = False
    frame_ok: bool = False  # 最近一次讀取攝影機是否成功（False 可能是斷線）。
    error: str | None = None


class CameraWorker:
    """開攝影機、持續擷取/偵測（可選即時預覽），供主執行緒輪詢最新結果。"""

    def __init__(
        self,
        device: str,
        width: int = 1280,
        height: int = 720,
        fps: int = 30,
        color_profile_path: str = color.DEFAULT_PATH,
        calibration_method: str = "points",
        calibration_path: str = calibration.DEFAULT_PATH,
        depth_calibration_path: str = depth_calibration.DEFAULT_PATH,
        show_preview: bool = True,
        trail_seconds: float = 2.0,
        min_area: float = 50.0,
        max_area: float = 200000.0,
        disable_autofocus: bool = True,
        focus: int | None = None,
        disable_auto_exposure: bool = False,
        exposure: int | None = None,
        disable_auto_wb: bool = True,
        hue_override: int | None = None,
        hue_tolerance_override: int | None = None,
        sat_min_override: int | None = None,
        val_min_override: int | None = None,
    ):
        self.show_preview = show_preview
        profile = color.ColorProfile.try_load(color_profile_path)
        hue = hue_override if hue_override is not None else profile.hue
        hue_tol = (
            hue_tolerance_override
            if hue_tolerance_override is not None
            else profile.hue_tolerance
        )
        sat_min = sat_min_override if sat_min_override is not None else profile.sat_min
        val_min = val_min_override if val_min_override is not None else profile.val_min

        self.tracker = BallTracker(
            device,
            width,
            height,
            fps,
            hue,
            hue_tol,
            sat_min,
            val_min,
            min_area,
            max_area,
            disable_autofocus,
            focus,
            disable_auto_exposure,
            exposure,
            disable_auto_wb,
        )
        # calibration_method 決定載入哪一種校正（見 __main__.py 的
        # --calibration-method）："points" 是多點透視校正，"depth" 是靠球的
        # 視覺直徑換算深度（只需 1 個參考點，見 depth_calibration.py 的說
        # 明），兩者都實作同一個 calibrated/to_platform_mm(det) 介面。
        self.calibration_method = calibration_method
        if calibration_method == "depth":
            self.calib: calibration.Calibration | depth_calibration.DepthCalibration = (
                depth_calibration.DepthCalibration.try_load(depth_calibration_path)
            )
        else:
            self.calib = calibration.Calibration.try_load(calibration_path)
        self.trail = viz.Trail(trail_seconds)

        self._lock = threading.Lock()
        self._state = CameraState(
            calibrated=self.calib.calibrated, color_set=self.tracker.hue is not None
        )
        self._running = False
        self._thread: threading.Thread | None = None
        # 目標點（PID 的固定目標、繞圈的瞬時目標）的平台 mm 座標，由呼叫端
        # （heatmap.py，看得到韌體 STAT 的 mode/tx/ty/orbit_angle）每幀更新；
        # None 表示目前模式沒有目標點可畫（例如指定傾角模式）。跟偵測結果
        # 分開一把鎖，寫入頻率跟偵測迴圈不同步，不必互相等待。
        self._target_lock = threading.Lock()
        self._target_mm: tuple[float, float] | None = None

    def set_target(self, target_mm: tuple[float, float] | None) -> None:
        """設定（或清除，傳 None）目前要畫在 annotated 視窗上的目標點。"""
        with self._target_lock:
            self._target_mm = target_mm

    def start(self) -> None:
        self.tracker.open()
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        # cv2 的視窗（Qt backend）必須在建立它們的同一個執行緒銷毀，所以視窗
        # 清理放在 _run() 自己的 finally 區塊，這裡只負責停止迴圈、等執行緒
        # 結束、關攝影機（VideoCapture.release() 不是 GUI 物件，哪個執行緒呼
        # 叫都可以）。
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self.tracker.close()

    def snapshot(self) -> CameraState:
        with self._lock:
            return CameraState(**vars(self._state))

    def _run(self) -> None:
        try:
            self._loop()
        finally:
            # 在建立這些視窗的同一個執行緒（這裡）銷毀，Qt backend 的視窗物件
            # 不能跨執行緒操作（實測過跨執行緒呼叫 destroyWindow 會印
            # QObject 警告，見 stop() 的註解）。
            if self.show_preview:
                for name in (
                    "camera_ball raw",
                    "camera_ball mask",
                    "camera_ball annotated",
                ):
                    try:
                        cv2.destroyWindow(name)
                    except cv2.error:
                        pass

    def _loop(self) -> None:
        while self._running:
            ok, frame = self.tracker.read_frame()
            if not ok:
                with self._lock:
                    self._state.frame_ok = False
                continue

            err = None
            if self.tracker.hue is None:
                det = Detection(present=False)
                mask = np.zeros(frame.shape[:2], dtype=np.uint8)
            else:
                try:
                    det, mask = self.tracker.detect(frame)
                except RuntimeError as e:
                    det = Detection(present=False)
                    mask = np.zeros(frame.shape[:2], dtype=np.uint8)
                    err = str(e)

            calibrated = self.calib.calibrated
            x_mm = y_mm = 0.0
            if det.present and calibrated:
                x_mm, y_mm = self.calib.to_platform_mm(det)

            with self._lock:
                self._state = CameraState(
                    present=det.present and calibrated,
                    x_mm=x_mm,
                    y_mm=y_mm,
                    detected=det.present,
                    px=det.px,
                    py=det.py,
                    calibrated=calibrated,
                    color_set=self.tracker.hue is not None,
                    frame_ok=True,
                    error=err,
                )

            if self.show_preview:
                # cv2.putText() 的內建字型（Hershey）不支援中文，畫出來會變
                # 成一串問號，所以這裡（會疊在畫面上的文字）全部用英文，中文
                # 說明只印在終端機（print()，不受這個限制）。
                text = (
                    f"present mm=({x_mm:+.1f},{y_mm:+.1f})"
                    if det.present and calibrated
                    else (
                        "ball detected but not calibrated" if det.present else "no ball"
                    )
                )
                self.trail.push(det)
                raw_vis = frame.copy()
                self.trail.draw(raw_vis)
                cv2.imshow("camera_ball raw", raw_vis)
                cv2.imshow(
                    "camera_ball mask", viz.mask_to_bgr_with_trail(mask, self.trail)
                )
                annotated = viz.draw_annotated(frame, det, text, self.trail)
                with self._target_lock:
                    target_mm = self._target_mm
                if target_mm is not None and calibrated:
                    try:
                        tx_px, ty_px = self.calib.to_pixel(*target_mm)
                        viz.draw_target(annotated, tx_px, ty_px)
                    except (RuntimeError, AttributeError):
                        # 沒有 to_pixel()（理論上兩種校正類別都有）或校正檔
                        # 缺參考距離（depth 校正的舊檔，見
                        # DepthCalibration.to_pixel() 的說明）：畫不出來就不
                        # 畫，不影響其他偵測/追蹤功能。
                        pass
                cv2.imshow("camera_ball annotated", annotated)
                cv2.waitKey(1)
