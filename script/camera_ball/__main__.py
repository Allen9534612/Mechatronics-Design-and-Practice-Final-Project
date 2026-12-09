"""720p30fps 鏡頭球位置追蹤的命令列入口。

用法（在 script/ 目錄下執行，見套件 docstring）：
    python -m camera_ball --list-devices          # 先確認要用哪個 /dev/videoN
    python -m camera_ball --device /dev/video2 --calibrate
    python -m camera_ball --device /dev/video2     # 校正過一次後，之後直接追蹤

一次只能有一個程式佔用序列埠：追蹤鏡頭時請先關掉 heatmap.py（或反之）。
"""

from __future__ import annotations

import argparse
import sys
import time

import cv2

from . import calibration, serial_link
from .tracker import BallTracker, list_devices


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="camera_ball",
        description=(
            "720p30fps 鏡頭二值化球位置追蹤，取代/輔助 VL53L7CX 的球位置估測"
            "（韌體端見 include/Config.h 的 i/e 指令、src/main.cpp 的 "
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
        "--threshold",
        type=int,
        default=None,
        help="二值化門檻 0~255；預設用 Otsu 自動門檻",
    )
    p.add_argument(
        "--invert",
        action="store_true",
        help="球比背景暗時加這個（預設假設球比背景亮）",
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
        "--calibrate", action="store_true", help="先執行互動式校正，再開始追蹤"
    )
    p.add_argument(
        "--calibration",
        default=calibration.DEFAULT_PATH,
        help="校正檔路徑（預設跟套件放在一起）",
    )
    p.add_argument(
        "--no-preview", action="store_true", help="不開預覽視窗（例如沒有螢幕環境）"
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


def _draw_overlay(frame, det, text):
    vis = frame.copy()
    if det.present:
        cv2.circle(
            vis, (int(det.px), int(det.py)), max(int(det.radius), 2), (0, 255, 0), 2
        )
        cv2.circle(vis, (int(det.px), int(det.py)), 3, (0, 0, 255), -1)
    cv2.putText(vis, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    return vis


def run_calibration(
    tracker: BallTracker, out_path: str
) -> calibration.Calibration | None:
    """互動式校正：依序把球放到已知的平台座標上，按 SPACE 記錄對應的像素座標。

    座標系比照既有慣例（盤面中心為原點，跟 g/t 指令一致），所以校正點請用同一
    套 mm 座標，鏡頭追蹤到的球位置才能直接接到現有的 PID/目標點邏輯上。
    """
    print(
        "== 鏡頭校正 ==\n"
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
            cv2.imshow("camera_ball calibration", _draw_overlay(frame, det, text))
            cv2.imshow("camera_ball mask", mask)
            key = cv2.waitKey(1) & 0xFF
            if key == 27:  # ESC
                break
            if key == 32:  # SPACE
                if det.present:
                    captured = (det.px, det.py)
                    break
                print("這一幀沒偵測到球，再對準一點或檢查門檻設定")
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


def run_tracking(
    tracker: BallTracker,
    calib: calibration.Calibration,
    link: serial_link.FirmwareLink | None,
    args: argparse.Namespace,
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
                    mx, my = calib.to_platform_mm(det.px, det.py)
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
                    mx, my = calib.to_platform_mm(det.px, det.py)
                    text = f"present mm=({mx:+.1f},{my:+.1f}) area={det.area:.0f}"
                elif det.present:
                    text = f"present px=({det.px:.0f},{det.py:.0f}) 未校正 area={det.area:.0f}"
                else:
                    text = "no ball"
                cv2.imshow("camera_ball", _draw_overlay(frame, det, text))
                cv2.imshow("camera_ball mask", mask)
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

    tracker = BallTracker(
        args.device,
        args.width,
        args.height,
        args.fps,
        args.threshold,
        args.invert,
        args.min_area,
        args.max_area,
    )
    try:
        tracker.open()
    except RuntimeError as e:
        print(f"錯誤：{e}", file=sys.stderr)
        return 1

    link: serial_link.FirmwareLink | None = None
    try:
        calib = calibration.Calibration.try_load(args.calibration)
        if args.calibrate or not calib.calibrated:
            result = run_calibration(tracker, args.calibration)
            if result is not None:
                calib = result
        if not calib.calibrated:
            print("警告：尚未校正，偵測到的球只會顯示像素座標，不會送給韌體。")

        if not args.dry_run:
            try:
                link = serial_link.FirmwareLink(args.port, args.baud)
            except RuntimeError as e:
                print(f"錯誤：{e}", file=sys.stderr)
                return 1

        run_tracking(tracker, calib, link, args)
    finally:
        tracker.close()
        cv2.destroyAllWindows()
        if link is not None:
            link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
