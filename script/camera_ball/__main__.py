"""720p30fps 鏡頭球位置追蹤的命令列入口。

用法（在 script/ 目錄下執行，見套件 docstring）：
    python -m camera_ball --list-devices          # 先確認要用哪個 /dev/videoN
    python -m camera_ball --device /dev/video2 --pick-color --calibrate
    python -m camera_ball --device /dev/video2     # 都校正過一次後，之後直接追蹤

追蹤時會開三個預覽視窗：camera_ball raw（原始畫面）、camera_ball mask（色相
二值化後的遮罩）、camera_ball annotated（標註出算出的球位置），方便確認偵測
對不對。一次只能有一個程式佔用序列埠：追蹤鏡頭時請先關掉 heatmap.py（或
反之）。
"""

from __future__ import annotations

import argparse
import os
import sys
import time

import cv2
import numpy as np

from . import calibration, color, depth_calibration, serial_link, viz
from .tracker import BallTracker, Detection, list_devices

CalibrationLike = calibration.Calibration | depth_calibration.DepthCalibration


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="camera_ball",
        description=(
            "720p30fps 鏡頭色彩二值化球位置追蹤，取代/輔助 VL53L7CX 的球位置"
            "估測（韌體端見 include/Config.h 的 i/e 指令、src/main.cpp 的 "
            "BallSource）。"
        ),
    )
    p.add_argument(
        "--device",
        default="/dev/video2",
        help="攝影機裝置路徑（預設 /dev/video2；用 --list-devices 查有哪些）",
    )
    p.add_argument(
        "--list-devices", action="store_true", help="列出可開啟的攝影機裝置後離開"
    )
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--fps", type=int, default=30)

    p.add_argument(
        "--pick-color",
        action="store_true",
        help="先互動選取球的顏色（在預覽視窗點一下球），再開始後續流程",
    )
    p.add_argument(
        "--color-profile",
        default=color.DEFAULT_PATH,
        help="顏色設定檔路徑（預設跟套件放在一起）",
    )
    p.add_argument("--hue", type=int, default=None, help="手動指定色相 0~179，略過點選")
    p.add_argument(
        "--hue-tolerance", type=int, default=12, help="色相容許範圍（+-，預設 12）"
    )
    p.add_argument("--sat-min", type=int, default=80, help="飽和度下限 0~255")
    p.add_argument("--val-min", type=int, default=60, help="明度下限 0~255")

    p.add_argument(
        "--keep-autofocus",
        dest="disable_autofocus",
        action="store_false",
        default=True,
        help="不要關閉自動對焦（預設會關閉，固定追蹤場景不需要鏡頭自己對焦）",
    )
    p.add_argument(
        "--focus", type=int, default=None, help="手動對焦值（鏡頭/驅動相關，需自行試）"
    )
    p.add_argument(
        "--disable-auto-exposure",
        action="store_true",
        default=False,
        help="關閉自動曝光，改用固定值（預設保留自動曝光——實測對色相穩定"
        "度影響不大，隨便指定的手動值反而容易過曝/欠曝把色相弄壞，見 "
        "tracker.py 的說明）",
    )
    p.add_argument(
        "--exposure",
        type=int,
        default=None,
        help="手動曝光值（需搭配 --disable-auto-exposure，鏡頭/驅動相關、"
        "沒有通用值，請先用預覽視窗確認畫面沒有過曝/欠曝再使用）",
    )
    p.add_argument(
        "--keep-auto-wb",
        dest="disable_auto_wb",
        action="store_false",
        default=True,
        help="不要關閉自動白平衡（預設會關閉，避免色溫飄移讓色相判斷跟著漂移）",
    )

    p.add_argument(
        "--min-area", type=float, default=50.0, help="合格輪廓最小面積（像素^2）"
    )
    p.add_argument(
        "--max-area", type=float, default=200000.0, help="合格輪廓最大面積（像素^2）"
    )
    p.add_argument("--port", default=None, help="ESP32 序列埠（預設自動偵測）")
    p.add_argument("--baud", type=int, default=serial_link.BAUD_RATE)
    p.add_argument(
        "--rate",
        type=float,
        default=30.0,
        help="送給韌體的最高頻率 Hz，0=不限制（每幀都送）",
    )
    p.add_argument(
        "--calibrate",
        action="store_true",
        help="先執行互動式位置校正，再開始追蹤（用 --calibration-method 選校正方式）",
    )
    p.add_argument(
        "--calibration-method",
        choices=["points", "depth"],
        default=None,
        help="位置校正方式：points=多點透視校正（4~8 點，精確但每點都要在平"
        "台上量準 x/y 座標）；depth=靠球的視覺大小換算深度（只需 1 點，但要"
        "垂直架在平台正上方、精確度較差，見 depth_calibration.py 的說明）；"
        "不指定時依現有的校正檔自動判斷（兩種都有/都沒有時選 points）",
    )
    p.add_argument(
        "--calibration",
        default=calibration.DEFAULT_PATH,
        help="多點校正檔路徑（--calibration-method points，預設跟套件放在一起）",
    )
    p.add_argument(
        "--depth-calibration",
        default=depth_calibration.DEFAULT_PATH,
        help="深度校正檔路徑（--calibration-method depth，預設跟套件放在一起）",
    )
    p.add_argument(
        "--ball-diameter-mm",
        type=float,
        default=40.0,
        help="球的真實直徑 mm（--calibration-method depth 用，預設 40mm 標準"
        "乒乓球，實際商品可能有 ±1mm 誤差，誤差會線性反映到換算出的距離）",
    )
    p.add_argument(
        "--depth-rotation-deg",
        type=float,
        default=0.0,
        help="depth 校正算出的 x/y 方向跟平台不符時，用這個旋轉角度修正（度）",
    )
    p.add_argument(
        "--depth-flip-x", action="store_true", help="depth 校正的 x 方向相反時加這個"
    )
    p.add_argument(
        "--depth-flip-y", action="store_true", help="depth 校正的 y 方向相反時加這個"
    )
    p.add_argument(
        "--no-preview", action="store_true", help="不開預覽視窗（例如沒有螢幕環境）"
    )
    p.add_argument(
        "--trail-seconds",
        type=float,
        default=2.0,
        help="預覽視窗顯示最近幾秒的球位置軌跡，0=不畫軌跡",
    )
    p.add_argument(
        "--no-switch-source",
        dest="switch_source",
        action="store_false",
        default=True,
        help="不要自動送 i cam（開始）/ i ir（結束），手動切換球位置來源",
    )
    p.add_argument(
        "--dry-run",
        action="store_true",
        help="只開攝影機偵測、不連接序列埠（除錯/校正用）",
    )
    return p


def _show_views(
    raw: np.ndarray, mask: np.ndarray, det: Detection, text: str, trail: viz.Trail
) -> None:
    """同時顯示原始畫面、二值化遮罩、標註球位置後的畫面，三者都疊上最近一段
    時間的球位置軌跡（見 viz.Trail），方便確認偵測隨時間有沒有跳動/漂移。"""
    trail.push(det)
    raw_vis = raw.copy()
    trail.draw(raw_vis)
    cv2.imshow("camera_ball raw", raw_vis)
    cv2.imshow("camera_ball mask", viz.mask_to_bgr_with_trail(mask, trail))
    cv2.imshow("camera_ball annotated", viz.draw_annotated(raw, det, text, trail))


def run_color_pick(
    tracker: BallTracker, out_path: str, trail: viz.Trail
) -> color.ColorProfile | None:
    """互動選色：在預覽視窗點一下球所在的位置，取樣該點的色相當目標顏色。

    即時用剛取樣的顏色重算遮罩讓使用者立刻看到效果，覺得可以再按 SPACE 確認
    存檔；ESC 放棄（保留呼叫前的顏色設定，通常是尚未設定）。
    """
    print(
        "== 顏色校正 ==\n"
        "在「camera_ball raw」視窗裡點一下球本體（盡量點中間，避開反光的亮點），"
        "滑鼠移到哪就會即時預覽那個顏色的遮罩；滿意後按 SPACE 確認存檔，ESC 放棄。"
    )
    picked = {"bgr": None}

    def on_mouse(event, x, y, _flags, _userdata):
        if event == cv2.EVENT_LBUTTONDOWN:
            picked["bgr"] = (x, y)

    cv2.namedWindow("camera_ball raw")
    cv2.setMouseCallback("camera_ball raw", on_mouse)

    saved_hue = tracker.hue
    while True:
        ok, frame = tracker.read_frame()
        if not ok:
            continue
        if picked["bgr"] is not None:
            x, y = picked["bgr"]
            if 0 <= y < frame.shape[0] and 0 <= x < frame.shape[1]:
                hue = tracker.set_color_from_bgr(tuple(int(c) for c in frame[y, x]))
                print(f"已取樣：({x},{y}) -> hue={hue}")
            picked["bgr"] = None

        if tracker.hue is not None:
            try:
                mask, _ = tracker.binarize(frame)
            except RuntimeError:
                mask = np.zeros(frame.shape[:2], dtype=np.uint8)
            text = f"hue={tracker.hue}  click raw to sample  SPACE=confirm ESC=cancel"
        else:
            mask = np.zeros(frame.shape[:2], dtype=np.uint8)
            text = "not sampled yet, click the ball in the raw window"
        det = Detection(present=False)
        _show_views(frame, mask, det, text, trail)

        key = cv2.waitKey(1) & 0xFF
        if key == 27:  # ESC
            tracker.hue = saved_hue
            print("已放棄顏色校正")
            return None
        if key == 32 and tracker.hue is not None:  # SPACE
            profile = color.ColorProfile(
                tracker.hue, tracker.hue_tolerance, tracker.sat_min, tracker.val_min
            )
            profile.save(out_path)
            print(f"顏色校正完成，已存到 {out_path}")
            return profile


def run_calibration(
    tracker: BallTracker, out_path: str, trail: viz.Trail
) -> calibration.Calibration | None:
    """互動式校正：依序把球放到已知的平台座標上，按 SPACE 記錄對應的像素座標。

    座標系比照既有慣例（盤面中心為原點，跟 g/t 指令一致），所以校正點請用同一
    套 mm 座標，鏡頭追蹤到的球位置才能直接接到現有的 PID/目標點邏輯上。
    """
    print(
        "== 位置校正 ==\n"
        "依序把球放到已知的平台座標 (mm) 上，輸入座標後在預覽視窗按 SPACE 記錄；"
        "至少需要 4 點，建議 5~8 點分散在盤面各處。輸入空字串結束並計算。"
    )
    points_px: list[tuple[float, float]] = []
    points_mm: list[tuple[float, float]] = []
    while True:
        try:
            raw = input(
                f"第 {len(points_px) + 1} 點的平台座標 x y (mm)，直接 Enter 結束並計算: "
            ).strip()
        except EOFError:
            # 非互動環境（沒有終端機可輸入）：視為提前結束，不當成程式錯誤。
            print("\n（沒有可輸入的終端機，提前結束校正）")
            break
        if raw == "":
            break
        parts = raw.split()
        if len(parts) != 2:
            print("格式錯誤，需要兩個數字，例如: 0 0")
            continue
        try:
            mx, my = float(parts[0]), float(parts[1])
        except ValueError:
            print("格式錯誤，需要兩個數字，例如: 0 0")
            continue

        print("請把球移到這個位置，對準後按視窗內的 SPACE 記錄（ESC 放棄這一點）")
        captured = None
        while True:
            ok, frame = tracker.read_frame()
            if not ok:
                continue
            det, mask = tracker.detect(frame)
            text = f"target mm=({mx:.1f},{my:.1f})  SPACE=capture  ESC=skip"
            _show_views(frame, mask, det, text, trail)
            key = cv2.waitKey(1) & 0xFF
            if key == 27:  # ESC
                break
            if key == 32:  # SPACE
                if det.present:
                    captured = (det.px, det.py)
                    break
                print("這一幀沒偵測到球，再對準一點或檢查顏色/面積設定")
        if captured:
            points_px.append(captured)
            points_mm.append((mx, my))
            print(
                f"已記錄第 {len(points_px)} 點：像素 "
                f"({captured[0]:.1f}, {captured[1]:.1f}) <-> mm ({mx:.1f}, {my:.1f})"
            )

    if len(points_px) < 4:
        print(f"錯誤：只記錄到 {len(points_px)} 點，至少需要 4 點，取消校正")
        return None
    calib = calibration.Calibration.from_points(points_px, points_mm)
    calib.save(out_path)
    print(f"校正完成，已存到 {out_path}")
    return calib


def run_depth_calibration(
    tracker: BallTracker,
    out_path: str,
    ball_diameter_mm: float,
    rotation_deg: float,
    flip_x: bool,
    flip_y: bool,
    trail: viz.Trail,
) -> depth_calibration.DepthCalibration | None:
    """互動式深度校正：只需要 1 個參考點。

    把球放在平台中心（視為座標原點），量出鏡頭到球的實際垂直距離 (mm)——這通
    常比在圓形平台上標定、測量多組精確 x/y 座標容易，只是一條直線距離。輸入
    距離後在預覽視窗按 SPACE，記錄當下偵測到的像素位置與視覺直徑，換算出相機
    焦距（見 depth_calibration.py 的公式）。

    假設鏡頭垂直架在平台正上方、光軸對準平台中心；x/y 方向是否符合平台慣例
    （跟 g/t 指令同一套）需要之後移動球實際確認，不對的話用 rotation_deg/
    flip_x/flip_y 修正。
    """
    print(
        "== 深度校正（1 點）==\n"
        "把球放在平台中心（座標視為原點），量出鏡頭到球中心的實際垂直距離 "
        "(mm)，輸入該距離（建議鏡頭確實垂直架在平台正上方，結果才準確）。"
    )
    try:
        raw = input("鏡頭到球（平台中心處）的距離 (mm)：").strip()
    except EOFError:
        print("\n（沒有可輸入的終端機，取消深度校正）")
        return None
    try:
        distance_mm = float(raw)
    except ValueError:
        print("格式錯誤，需要一個數字，取消深度校正")
        return None
    if distance_mm <= 0:
        print("錯誤：距離必須大於 0，取消深度校正")
        return None

    print("請把球放在平台中心，對準後按視窗內的 SPACE 記錄（ESC 放棄）")
    while True:
        ok, frame = tracker.read_frame()
        if not ok:
            continue
        det, mask = tracker.detect(frame)
        if det.present:
            text = (
                f"distance={distance_mm:.1f}mm diameter={det.radius * 2:.1f}px "
                "SPACE=capture ESC=cancel"
            )
        else:
            text = "no ball detected, aim at center"
        _show_views(frame, mask, det, text, trail)
        key = cv2.waitKey(1) & 0xFF
        if key == 27:  # ESC
            print("已放棄深度校正")
            return None
        if key == 32 and det.present:  # SPACE
            try:
                calib = depth_calibration.DepthCalibration.from_reference(
                    det.radius * 2,
                    distance_mm,
                    (det.px, det.py),
                    ball_diameter_mm,
                    rotation_deg,
                    flip_x,
                    flip_y,
                )
            except ValueError as e:
                print(f"錯誤：{e}，取消深度校正")
                return None
            calib.save(out_path)
            print(f"深度校正完成（focal_px={calib.focal_px:.1f}），已存到 {out_path}")
            return calib


def run_tracking(
    tracker: BallTracker,
    calib: CalibrationLike,
    link: serial_link.FirmwareLink | None,
    args: argparse.Namespace,
    trail: viz.Trail,
) -> None:
    if link is not None and args.switch_source:
        link.set_source(camera=True)
    print(
        "開始追蹤，Ctrl+C 結束"
        + ("（ESC 也可以，預覽視窗聚焦時）" if not args.no_preview else "")
        + "。"
    )

    min_interval = 1.0 / args.rate if args.rate > 0 else 0.0
    last_send = 0.0
    warned_uncalibrated = False
    try:
        while True:
            ok, frame = tracker.read_frame()
            if not ok:
                continue
            det, mask = tracker.detect(frame)

            now = time.time()
            if link is not None and now - last_send >= min_interval:
                last_send = now
                if det.present and calib.calibrated:
                    mx, my = calib.to_platform_mm(det)
                    link.send_ball(True, mx, my)
                else:
                    if det.present and not calib.calibrated and not warned_uncalibrated:
                        warned_uncalibrated = True
                        print(
                            "警告：尚未校正，偵測到球但無法換算成平台座標，持續送 e none"
                        )
                    link.send_ball(False)

            if not args.no_preview:
                if det.present and calib.calibrated:
                    mx, my = calib.to_platform_mm(det)
                    text = f"present mm=({mx:+.1f},{my:+.1f}) area={det.area:.0f}"
                elif det.present:
                    text = (
                        f"present px=({det.px:.0f},{det.py:.0f}) uncalibrated "
                        f"area={det.area:.0f}"
                    )
                else:
                    text = "no ball"
                _show_views(frame, mask, det, text, trail)
                if cv2.waitKey(1) & 0xFF == 27:
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if link is not None and args.switch_source:
            link.set_source(camera=False)


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    if args.list_devices:
        list_devices()
        return 0

    profile = color.ColorProfile.try_load(args.color_profile)
    if args.hue is not None:
        profile = color.ColorProfile(
            args.hue, args.hue_tolerance, args.sat_min, args.val_min
        )

    tracker = BallTracker(
        args.device,
        args.width,
        args.height,
        args.fps,
        profile.hue,
        profile.hue_tolerance,
        profile.sat_min,
        profile.val_min,
        args.min_area,
        args.max_area,
        args.disable_autofocus,
        args.focus,
        args.disable_auto_exposure,
        args.exposure,
        args.disable_auto_wb,
    )
    try:
        tracker.open()
    except RuntimeError as e:
        print(f"錯誤：{e}", file=sys.stderr)
        return 1

    trail = viz.Trail(args.trail_seconds)
    link: serial_link.FirmwareLink | None = None
    try:
        if args.pick_color or not profile.is_set:
            picked = run_color_pick(tracker, args.color_profile, trail)
            if picked is None and not profile.is_set:
                print("錯誤：尚未設定目標顏色，無法偵測，結束程式", file=sys.stderr)
                return 1

        calibration_method = args.calibration_method
        if calibration_method is None:
            # 沒指定時依現有的校正檔自動判斷：只有 depth 校正檔、沒有 points
            # 校正檔，才選 depth（這是明確的訊號，使用者上次做的是深度校
            # 正）；其餘情況（兩個都有/都沒有）維持 points 這個原本的預設，
            # 不去猜使用者比較想用哪一種。
            has_points = os.path.exists(args.calibration)
            has_depth = os.path.exists(args.depth_calibration)
            calibration_method = "depth" if (has_depth and not has_points) else "points"
            print(
                f">> 未指定 --calibration-method，依現有校正檔自動選擇：{calibration_method}"
            )

        calib: CalibrationLike
        if calibration_method == "depth":
            calib = depth_calibration.DepthCalibration.try_load(args.depth_calibration)
            if args.calibrate or not calib.calibrated:
                depth_result = run_depth_calibration(
                    tracker,
                    args.depth_calibration,
                    args.ball_diameter_mm,
                    args.depth_rotation_deg,
                    args.depth_flip_x,
                    args.depth_flip_y,
                    trail,
                )
                if depth_result is not None:
                    calib = depth_result
        else:
            calib = calibration.Calibration.try_load(args.calibration)
            if args.calibrate or not calib.calibrated:
                points_result = run_calibration(tracker, args.calibration, trail)
                if points_result is not None:
                    calib = points_result
        if not calib.calibrated:
            print("警告：尚未校正位置，偵測到的球只會顯示像素座標，不會送給韌體。")

        if not args.dry_run:
            try:
                link = serial_link.FirmwareLink(args.port, args.baud)
            except RuntimeError as e:
                print(f"錯誤：{e}", file=sys.stderr)
                return 1

        run_tracking(tracker, calib, link, args, trail)
    finally:
        tracker.close()
        cv2.destroyAllWindows()
        if link is not None:
            link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
