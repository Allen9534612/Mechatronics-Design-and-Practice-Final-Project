#!/usr/bin/env python3
"""平衡球平台監控介面（OpenGL，可縮放視窗）。

左側顯示資料流數值（感測器、位置估測、PID、伺服），中間為距離熱圖，右側為
可調項與提示。指令經 pyserial 送給 ESP32，顯示值以韌體回報的 STAT 為準。

用法：
    python script/heatmap.py [--port COM5] [--demo] [--gpu high]
    python script/heatmap.py --camera /dev/video2   # 同時啟動鏡頭球位置追蹤

快捷鍵：4/8 解析度、R 自動平衡、L 回水平、C 切換鏡頭/紅外線球位置來源
（需 --camera）、/ 輸入指令、F11 全螢幕、Esc 離開。

--camera 會在背景執行緒開攝影機、用 camera_ball 套件的色相二值化持續偵測球
位置，但完全不會另外開序列埠——偵測結果只在本機行程內交給這裡唯一的那條
序列埠連線，C 鍵切換「要不要把偵測結果送給韌體」。顏色/位置校正不在這裡做，
第一次使用請先單獨執行一次（不占用序列埠）：
    python -m camera_ball --device /dev/video2 --pick-color --calibrate --dry-run
"""

import argparse
import ctypes
import math
import os
import random
import re
import subprocess
import sys
import threading
import time
import traceback
from collections import deque

# 必須在 pygame 初始化前設定，否則 Windows 會把視窗位圖放大而變模糊。
os.environ.setdefault("SDL_WINDOWS_DPI_AWARENESS", "permonitorv2")

import moderngl
import numpy as np
import pygame
import serial
import serial.tools.list_ports

BAUD_RATE = 115200

# 顯示用常數，需與 include/Config.h 的同名常數一致（韌體才是真正的權威，
# 這裡只用來在送出指令前先擋掉明顯超出範圍的值）。
# 以下四個只是「還沒收到 STAT 時」的後備值。韌體會在 STAT 末端回報實際的
# 高度與伺服安全角度上下限（Config.h 是唯一來源），連上之後一律以 STAT 為準，
# 不要在這裡改設定——改 include/Config.h。
SERVO_MIN_DEG = 40.0  # 後備值；實際見 STAT 的 servo_min
SERVO_MAX_DEG = 140.0  # 後備值；實際見 STAT 的 servo_max
SERVO_CHANNELS = (0, 1, 2)
SENSOR_ROTATION_DEG = 0.0
SENSOR_FLIP_X = True
SENSOR_FLIP_Y = False
TOF_FOV_DEG = 60.0  # 需與 Config.h 的 TOF_FOV_DEG 一致，用來把目標點 mm 換算回格點。
HEIGHT_MIN_MM = 20.0  # 後備值；實際見 STAT 的 h_min
HEIGHT_MAX_MM = 140.0  # 後備值；實際見 STAT 的 h_max
SWEEP_MIN_PERIOD_S = 0.5  # 開迴路圓錐掃掠的週期下限
HOP_MIN_PERIOD_S = 0.2  # 開迴路高度振盪的週期下限
ORBIT_MIN_PERIOD_S = 2.0  # 閉迴路球繞圈的週期下限
ORBIT_MAX_RADIUS_MM = 40.0  # 閉迴路球繞圈的半徑上限
MOTOR_DELAY_MAX_MS = 500.0  # 需與 Config.h 的 MOTOR_BOUNCE_DELAY_MAX_MS 一致
MIN_SPAN_MM = 40  # 色階最小跨距，避免畫面接近平坦時對比被放大成雜訊

# 欄位順序需與 src/main.cpp 的 printStat() 一致。
STAT_FIELDS = [
    "mode",
    "present",
    "x",
    "y",
    "theta",
    "phi",
    "s1",
    "s2",
    "s3",
    "kp",
    "ki",
    "kd",
    "tx",
    "ty",
    "height",
    "max_tilt",
    "dist",
    "zones",
    "int_x",
    "int_y",
    "out_alpha",
    "d_alpha",
    "int_limit",
    "h_min",
    "h_max",
    "servo_min",
    "servo_max",
    "orbit_settling",
    "orbit_angle",
    "bdelay1",
    "bdelay2",
    "bdelay3",
    "ball_source",  # 0=紅外線陣列 1=鏡頭（見 include/Config.h 的 BallSource）
]
# 位置對應韌體的 enum Mode，新模式只能附加在末端。
MODE_NAMES = [
    "PID 自動平衡",
    "指定傾角",
    "直接角度",
    "圓錐掃掠",
    "高度振盪",
    "球繞圈",
    "閉迴路彈跳",
]

DESIGN_W, DESIGN_H = 1500, 760

# --------------------------------------------------------------------------
# 顯卡與 DPI
# --------------------------------------------------------------------------

GPU_PREF_KEY = r"Software\Microsoft\DirectX\UserGpuPreferences"
GPU_LEVELS = {"default": 0, "low": 1, "high": 2}
INTEGRATED_HINTS = (
    "intel",
    "uhd",
    "iris",
    "radeon graphics",
    "microsoft basic",
    "llvmpipe",
    "software",
)
DISCRETE_HINTS = ("nvidia", "geforce", "quadro", "radeon rx", "radeon pro")


def dpi_scale():
    """回傳系統 DPI 縮放倍率（非 Windows 為 1.0）。"""
    if sys.platform != "win32":
        return 1.0
    try:
        return ctypes.windll.user32.GetDpiForSystem() / 96.0
    except (AttributeError, OSError):
        return 1.0


def detect_gpus():
    """列出系統上的顯示卡名稱，失敗時回傳空 list。"""
    try:
        if sys.platform == "win32":
            cmd = [
                "powershell",
                "-NoProfile",
                "-Command",
                "Get-CimInstance Win32_VideoController | ForEach-Object { $_.Name }",
            ]
        elif sys.platform == "darwin":
            cmd = [
                "sh",
                "-c",
                "system_profiler SPDisplaysDataType | sed -n 's/.*Chipset Model: //p'",
            ]
        else:
            cmd = ["sh", "-c", "lspci | grep -Ei 'vga|3d|display' | cut -d: -f3-"]
        out = subprocess.run(
            cmd,
            capture_output=True,
            check=False,
            timeout=10,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        text = out.stdout.decode("utf-8", errors="replace")
        return [ln.strip() for ln in text.splitlines() if ln.strip()]
    except (OSError, subprocess.SubprocessError):
        return []


def is_integrated(name):
    name = re.sub(r"\((tm|r)\)", "", name.lower())
    return any(k in name for k in INTEGRATED_HINTS) and not any(
        k in name for k in DISCRETE_HINTS
    )


def get_gpu_preference(exe):
    """讀取 Windows 為 exe 設定的圖形偏好（0 預設、1 省電、2 高效能）。"""
    if sys.platform != "win32":
        return None
    import winreg

    try:
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER, GPU_PREF_KEY) as key:
            value, _ = winreg.QueryValueEx(key, exe)
    except OSError:
        return None
    for part in str(value).split(";"):
        if part.startswith("GpuPreference="):
            try:
                return int(part.split("=")[1])
            except ValueError:
                return None
    return None


def set_gpu_preference(exe, level):
    """設定 Windows 的圖形偏好，下次啟動該 exe 時生效。"""
    import winreg

    with winreg.CreateKey(winreg.HKEY_CURRENT_USER, GPU_PREF_KEY) as key:
        winreg.SetValueEx(key, exe, 0, winreg.REG_SZ, f"GpuPreference={level};")


def apply_gpu_option(choice):
    """依 --gpu 設定圖形偏好；設定有變更時以新偏好重新啟動自己。"""
    if choice == "auto" or sys.platform != "win32":
        if choice != "auto":
            print("--gpu 只支援 Windows，已忽略。")
        return
    level = GPU_LEVELS[choice]
    exe = sys.executable
    if get_gpu_preference(exe) == level or os.environ.get("HEATMAP_GPU_SET"):
        return
    set_gpu_preference(exe, level)
    print(f"已將 {exe} 的圖形偏好設為 {choice}，重新啟動中…")
    sys.exit(
        subprocess.call(
            [sys.executable] + sys.argv, env=dict(os.environ, HEATMAP_GPU_SET="1")
        )
    )


# --------------------------------------------------------------------------
# 資料與序列埠
# --------------------------------------------------------------------------


class Telemetry:
    """序列埠執行緒寫入、GUI 讀取的共用狀態。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.grid_n = 0
        self.dist = np.zeros((8, 8))
        self.cx = -1.0
        self.cy = -1.0
        self.frame_times = deque(maxlen=64)
        self.stat = None
        self.stat_time = 0.0
        self.log = deque(maxlen=200)
        self.status = "尚未連線"
        self.connected = False

    def add_log(self, text):
        # 序列埠雜訊可能夾帶空字元等控制字元，繪製文字時會拋出例外。
        text = "".join(ch for ch in text if ch.isprintable())
        if not text:
            return
        with self.lock:
            self.log.append(text)

    def push_data(self, n, dist, cx, cy):
        with self.lock:
            self.grid_n = n
            self.dist[:n, :n] = np.asarray(dist).reshape(n, n)
            self.cx, self.cy = cx, cy
            self.frame_times.append(time.time())

    def push_stat(self, stat):
        with self.lock:
            self.stat = stat
            self.stat_time = time.time()

    def snapshot(self):
        """回傳目前狀態的複本，供 GUI 一次讀取。"""
        with self.lock:
            now = time.time()
            recent = [t for t in self.frame_times if now - t <= 1.0]
            fps = 0.0
            if len(recent) >= 2:
                fps = (len(recent) - 1) / max(recent[-1] - recent[0], 1e-3)
            return {
                "n": self.grid_n,
                "dist": self.dist.copy(),
                "cx": self.cx,
                "cy": self.cy,
                "fps": fps,
                "stat": dict(self.stat) if self.stat else None,
                "stat_age": now - self.stat_time if self.stat else None,
                "log": list(
                    self.log
                ),  # 最多 200 筆（self.log 的 maxlen），供捲動回看。
                "status": self.status,
                "connected": self.connected,
            }


def parse_line(tel, line):
    """解析韌體的一行：DATA 與 STAT 更新狀態，其餘記為訊息。"""
    line = line.strip()
    if not line:
        return
    try:
        if line.startswith("DATA,"):
            p = line.split(",")
            n = int(p[1])
            if n in (4, 8) and len(p) == 2 + n * n + 2:
                tel.push_data(
                    n, [float(v) for v in p[2 : 2 + n * n]], float(p[-2]), float(p[-1])
                )
            return
        if line.startswith("STAT,"):
            p = line.split(",")
            if len(p) == 1 + len(STAT_FIELDS):
                tel.push_stat(dict(zip(STAT_FIELDS, map(float, p[1:]))))
            return
    except ValueError:
        return
    tel.add_log(line)


def find_port():
    """自動偵測開發板序列埠。

    用描述字串比對（Windows 上常見），但 Linux 下 pyserial 對同一顆 USB-UART
    晶片回報的描述可能只是泛用的 "USB Serial"，比對不到關鍵字，所以再用
    VID:PID 比對常見晶片（CH340/CP210x/FTDI）；兩者都比對不到時，優先選
    ttyUSB*/ttyACM*（真實外接裝置），避免 fallback 選到 Linux 內建的
    ttyS0~ttyS31 等虛擬序列埠。
    """
    keywords = ["CP210", "CH340", "UART", "SILICON LABS", "USB-SERIAL", "USB SERIAL"]
    known_vid_pid = {
        (0x1A86, 0x7523),  # CH340
        (0x10C4, 0xEA60),  # CP2102/CP2104 (Silicon Labs)
        (0x0403, 0x6001),  # FTDI FT232
    }
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if any(k in (p.description or "").upper() for k in keywords):
            return p.device
    for p in ports:
        if (p.vid, p.pid) in known_vid_pid:
            return p.device
    for p in ports:
        if "ttyUSB" in p.device or "ttyACM" in p.device:
            return p.device
    return ports[0].device if ports else None


class SerialLink:
    """以背景執行緒收發序列埠資料，斷線時自動重連。"""

    def __init__(self, tel, port=None, baud=BAUD_RATE):
        self.tel, self.port, self.baud = tel, port, baud
        self.ser = None
        self.running = True
        self.wlock = threading.Lock()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()

    def stop(self):
        self.running = False
        self.thread.join(timeout=1.0)
        if self.ser:
            try:
                self.ser.close()
            except serial.SerialException:
                pass

    def send(self, cmd):
        """送出一行指令，成功回傳 True。"""
        with self.wlock:
            if not (self.ser and self.ser.is_open):
                self.tel.add_log(f"[未連線] 無法送出: {cmd}")
                return False
            try:
                self.ser.write((cmd + "\n").encode("utf-8"))
                self.ser.flush()
            except serial.SerialException as e:
                self.tel.add_log(f"[送出失敗] {e}")
                return False
        self.tel.add_log(f"→ {cmd}")
        return True

    def send_quiet(self, cmd):
        """跟 send() 一樣但不寫進訊息紀錄，給鏡頭的 e 指令這種高頻率
        （~30Hz）持續送出的指令用，避免洗版；失敗也不記錄，連線狀態本來就
        有另一個機制在追蹤（_run() 的 tel.status/tel.connected）。"""
        with self.wlock:
            if not (self.ser and self.ser.is_open):
                return False
            try:
                self.ser.write((cmd + "\n").encode("utf-8"))
                self.ser.flush()
            except serial.SerialException:
                return False
        return True

    def _run(self):
        tel = self.tel
        while self.running:
            if not self.ser:
                port = self.port or find_port()
                if not port:
                    tel.status, tel.connected = "找不到序列埠，重試中…", False
                    time.sleep(1.0)
                    continue
                try:
                    self.ser = serial.Serial(
                        port, self.baud, timeout=0.1, write_timeout=0.5
                    )
                    tel.status, tel.connected = f"已連線 {port}", True
                    tel.add_log(f"[已開啟 {port}]")
                except serial.SerialException as e:
                    tel.status, tel.connected = f"無法開啟 {port}", False
                    tel.add_log(f"[錯誤] {e}")
                    time.sleep(1.0)
                    continue
            try:
                raw = self.ser.readline()
                if raw:
                    parse_line(tel, raw.decode("utf-8", errors="ignore"))
            except (serial.SerialException, OSError):
                tel.status, tel.connected = "連線中斷，重試中…", False
                try:
                    self.ser.close()
                except (serial.SerialException, OSError):
                    pass
                self.ser = None
                time.sleep(1.0)


class DemoLink:
    """模擬裝置：產生與韌體相同格式的資料，並回應同樣的指令。"""

    LEG_ANGLES = (120.0, 0.0, 240.0)
    LEVEL = (90.0, 85.5, 86.0)

    def __init__(self, tel):
        self.tel = tel
        self.running = True
        self.lock = threading.Lock()
        self.n = 4
        self.mode = 1  # 與韌體一致：開機是水平，不自動平衡。
        self.kp, self.ki, self.kd = 0.12, 0.01, 0.06
        self.out_alpha, self.d_alpha, self.int_limit = 0.65, 0.5, 3.0
        self.tx = self.ty = 0.0
        self.height = 92.6
        self.max_tilt = 15.0
        self.theta = self.phi = 0.0
        self.bx, self.by, self.vx, self.vy = 40.0, -25.0, 0.0, 0.0
        self.ix = self.iy = 0.0
        self.off_until = 0.0
        self.raw = None  # 直接角度模式下的三顆伺服角度。
        self.delay = [0.0, 0.0, 0.0]  # v/j 的三顆伺服延遲（ms），見 y 指令。
        self.sweep_theta, self.sweep_period, self.sweep_t0 = 5.0, 2.0, 0.0
        self.orbit_radius, self.orbit_period, self.orbit_t0 = 20.0, 3.0, 0.0
        self.offsets = [0.0, -4.5, -4.0]
        # 球位置來源：0=紅外線陣列（自己模擬球物理）、1=鏡頭（camera_ball/ 這
        # 類外部來源用 e 指令推送，demo 只是原樣採用、不另外模擬物理）。
        self.ball_source = 0
        self.cam_present = False
        self.cam_x = self.cam_y = 0.0
        self.thread = threading.Thread(target=self._run, daemon=True)
        tel.status, tel.connected = "DEMO 模擬資料", True

    def start(self):
        self.thread.start()

    def stop(self):
        self.running = False
        self.thread.join(timeout=1.0)

    def send(self, cmd):
        self.tel.add_log(f"→ {cmd}")
        return self._process(cmd)

    def send_quiet(self, cmd):
        """跟 send() 一樣但不寫進訊息紀錄，給鏡頭的 e 指令這種高頻率指令用，
        避免洗版（見 SerialLink.send_quiet() 的同名方法）。"""
        return self._process(cmd)

    def _process(self, cmd):
        p = cmd.split()
        try:
            with self.lock:
                c = p[0].lower() if p else ""
                if c == "4":
                    self.n = 4
                elif c == "8":
                    self.n = 8
                elif c == "r":
                    self.mode, self.ix, self.iy = 0, 0.0, 0.0
                    self.raw = None
                    self.tel.add_log(">> 恢復紅外線陣列自動控制")
                elif c == "l":
                    self.mode, self.theta, self.phi = 1, 0.0, 0.0
                    self.raw = None
                    self.tel.add_log(">> 回水平")
                elif c == "n":
                    self.off_until = time.time() + 2.0
                    self.tel.add_log(">> 球已移開，平台慢慢回水平")
                elif c == "p" and len(p) == 4:
                    self.kp, self.ki, self.kd = map(float, p[1:])
                    self.ix = self.iy = 0.0
                    self.tel.add_log(
                        f">> PID kp={self.kp:.4f} ki={self.ki:.4f} kd={self.kd:.4f}"
                    )
                elif c == "f" and len(p) == 4:
                    a, b, lim = map(float, p[1:])
                    if 0 < a <= 1 and 0 < b <= 1 and lim >= 0:
                        self.out_alpha, self.d_alpha, self.int_limit = a, b, lim
                        self.tel.add_log(
                            f">> 輸出 α={a:.2f}  D α={b:.2f}  積分上限={lim:.2f} 度"
                        )
                    else:
                        self.tel.add_log(">> 錯誤：α 需在 (0, 1]，積分上限需 >= 0")
                elif c == "y" and len(p) == 4:
                    dly = [float(x) for x in p[1:]]
                    if all(0 <= x <= MOTOR_DELAY_MAX_MS for x in dly):
                        self.delay = dly
                        self.tel.add_log(
                            f">> 馬達延遲（腳1/2/3）= "
                            f"{dly[0]:.0f}/{dly[1]:.0f}/{dly[2]:.0f} ms"
                        )
                    else:
                        self.tel.add_log(
                            f">> 錯誤：延遲需在 0 ~ {MOTOR_DELAY_MAX_MS:.0f} ms 之間"
                        )
                elif c == "g" and len(p) == 3:
                    self.tx, self.ty = float(p[1]), float(p[2])
                    self.tel.add_log(f">> 目標點 ({self.tx:.1f}, {self.ty:.1f}) mm")
                elif c == "h" and len(p) == 2:
                    self.height = float(p[1])
                    self.tel.add_log(f">> 高度 {self.height:.1f} mm")
                elif c == "t" and len(p) == 3:
                    th, ph = float(p[1]), float(p[2])
                    if 0 <= th <= self.max_tilt:
                        self.mode, self.theta, self.phi = 1, th, ph
                        self.raw = None
                        self.tel.add_log(f">> 傾斜 {th:.1f} 度，往 {ph:.1f} 度方向往下")
                    else:
                        self.tel.add_log(
                            f">> 錯誤：傾角需在 0 ~ {self.max_tilt:.1f} 度之間"
                        )
                elif c == "w" and len(p) == 3:
                    th, per = float(p[1]), float(p[2])
                    if 0 <= th <= self.max_tilt and per >= SWEEP_MIN_PERIOD_S:
                        self.mode, self.raw = 3, None
                        self.sweep_theta, self.sweep_period = th, per
                        self.sweep_t0 = time.time()
                        self.tel.add_log(
                            f">> 圓錐掃掠：傾角 {th:.1f} 度，每 {per:.2f} 秒繞一圈（l 回水平）"
                        )
                    else:
                        self.tel.add_log(">> (demo) 錯誤：傾角或週期超出範圍")
                elif c == "v" and len(p) == 3:
                    amp, per = float(p[1]), float(p[2])
                    if amp > 0 and per >= HOP_MIN_PERIOD_S:
                        self.mode, self.raw, self.theta = 4, None, 0.0
                        self.tel.add_log(
                            f">> 高度振盪：{self.height:.1f} ± {amp:.1f} mm，"
                            f"週期 {per:.2f} 秒（demo 不模擬高度對伺服角度的影響）"
                        )
                    else:
                        self.tel.add_log(">> (demo) 錯誤：振幅或週期超出範圍")
                elif c == "q" and len(p) == 3:
                    radius, per = float(p[1]), float(p[2])
                    if 0 < radius <= ORBIT_MAX_RADIUS_MM and per >= ORBIT_MIN_PERIOD_S:
                        self.mode, self.raw = 5, None
                        self.orbit_radius, self.orbit_period = radius, per
                        self.orbit_t0 = time.time()
                        self.ix = self.iy = 0.0
                        self.tel.add_log(
                            f">> 閉迴路繞圈：圓心 ({self.tx:.1f}, {self.ty:.1f})，"
                            f"半徑 {radius:.1f} mm，每 {per:.2f} 秒一圈"
                        )
                    else:
                        self.tel.add_log(">> (demo) 錯誤：半徑或週期超出範圍")
                elif c == "d" and len(p) == 4:
                    v = [float(x) for x in p[1:]]
                    if all(SERVO_MIN_DEG <= a <= SERVO_MAX_DEG for a in v):
                        self.mode, self.raw, self.theta = 2, v, 0.0
                        self.tel.add_log(
                            f">> 直接角度 {v[0]:.1f} / {v[1]:.1f} / {v[2]:.1f}"
                        )
                    else:
                        self.tel.add_log(
                            f">> 錯誤：角度需在 {SERVO_MIN_DEG:.0f} ~ {SERVO_MAX_DEG:.0f} 之間"
                        )
                elif c == "i" and len(p) == 2:
                    if p[1][0].lower() == "c":
                        self.ball_source = 1
                        self.cam_present = False
                        self.tel.add_log(">> 球位置來源：鏡頭")
                    elif p[1][0].lower() == "i":
                        self.ball_source = 0
                        self.tel.add_log(">> 球位置來源：紅外線陣列 (ToF)")
                    else:
                        self.tel.add_log(">> 格式：i ir | i cam")
                elif c == "e":
                    if len(p) >= 2 and p[1][0].lower() == "n":
                        self.cam_present = False
                    elif len(p) == 3:
                        self.cam_x, self.cam_y = float(p[1]), float(p[2])
                        self.cam_present = True
                    else:
                        self.tel.add_log(">> 格式：e x y | e none")
                elif c == "o":
                    if len(p) > 1 and p[1].lower() == "r":
                        self.offsets = [0.0, -4.5, -4.0]
                        self.tel.add_log(">> 已還原預設原點並清除儲存值")
                    elif self.mode != 2 or self.raw is None:
                        self.tel.add_log(">> 請先用 d 指令把平台調到水平，再寫入原點")
                    else:
                        self.offsets = [a - 90.0 for a in self.raw]
                        self.tel.add_log(
                            f">> 原點已寫入（斷電保留）：水平角度 {self.raw[0]:.1f} / {self.raw[1]:.1f} / {self.raw[2]:.1f}"
                        )
                else:
                    self.tel.add_log(">> (demo) 不支援這個指令")
        except ValueError:
            self.tel.add_log(">> (demo) 格式錯誤")
        return True

    def _servos(self):
        if self.raw:
            return list(self.raw)
        return [
            b + 3.0 * self.theta * math.cos(math.radians(self.phi - a))
            for a, b in zip(self.LEG_ANGLES, self.LEVEL)
        ]

    def _run(self):
        dt = 1.0 / 30
        last_stat = 0.0
        while self.running:
            t0 = time.time()
            with self.lock:
                if self.ball_source == 1:
                    # 鏡頭來源：球位置完全由 e 指令決定，不跑下面的自主物理
                    # 模擬（那是給「demo 自己假裝一顆球」用的）。
                    present = self.cam_present
                    if present:
                        self.bx, self.by = self.cam_x, self.cam_y
                    self.vx = self.vy = 0.0
                else:
                    present = (
                        t0 > self.off_until and abs(self.bx) < 70 and abs(self.by) < 70
                    )
                orbit_angle_deg = 0.0
                if self.mode in (0, 5):
                    if self.mode == 5:
                        ang = 2 * math.pi * (t0 - self.orbit_t0) / self.orbit_period
                        orbit_angle_deg = math.degrees(ang) % 360.0
                        tx = self.tx + self.orbit_radius * math.cos(ang)
                        ty = self.ty + self.orbit_radius * math.sin(ang)
                    else:
                        tx, ty = self.tx, self.ty
                    if present:
                        ex, ey = self.bx - tx, self.by - ty
                        self.ix = max(-300, min(300, self.ix + ex * dt))
                        self.iy = max(-300, min(300, self.iy + ey * dt))
                        ux = -(self.kp * ex + self.ki * self.ix + self.kd * self.vx)
                        uy = -(self.kp * ey + self.ki * self.iy + self.kd * self.vy)
                        mag = math.hypot(ux, uy)
                        self.theta = min(mag, self.max_tilt)
                        self.phi = (
                            math.degrees(math.atan2(uy, ux)) % 360
                            if mag > 1e-4
                            else 0.0
                        )
                    else:
                        self.theta *= 0.9
                elif self.mode == 3:
                    self.theta = self.sweep_theta
                    self.phi = (
                        360.0 * (t0 - self.sweep_t0) / self.sweep_period
                    ) % 360.0
                elif self.mode == 4:
                    self.theta = 0.0
                if self.ball_source == 0:
                    a = 9810.0 * 5.0 / 7.0 * math.sin(math.radians(self.theta)) * 0.15
                    self.vx = (
                        self.vx + a * math.cos(math.radians(self.phi)) * dt
                    ) * 0.99
                    self.vy = (
                        self.vy + a * math.sin(math.radians(self.phi)) * dt
                    ) * 0.99
                    self.bx += self.vx * dt
                    self.by += self.vy * dt
                    if (
                        not present
                        and t0 > self.off_until
                        and (abs(self.bx) >= 70 or abs(self.by) >= 70)
                    ):
                        self.off_until = t0 + 1.5
                        self.bx, self.by = (
                            random.uniform(-45, 45),
                            random.uniform(-45, 45),
                        )
                        self.vx = self.vy = 0.0
                n = self.n
                pitch = 60.0 / n
                gx = (n - 1) / 2 + math.degrees(math.atan2(self.bx, 300)) / pitch
                gy = (n - 1) / 2 + math.degrees(math.atan2(self.by, 300)) / pitch
                d = np.full((n, n), 300.0) + np.random.normal(0, 1.5, (n, n))
                yy, xx = np.mgrid[0:n, 0:n]
                if present:
                    d = d - 55.0 * np.exp(-((xx - gx) ** 2 + (yy - gy) ** 2) / 2.0)
                d[np.random.rand(n, n) < 0.03] = 0
                cx, cy = (gx, gy) if present else (-1.0, -1.0)
                stat = None
                if t0 - last_stat >= 0.1:
                    last_stat = t0
                    s = self._servos()
                    stat = dict(
                        zip(
                            STAT_FIELDS,
                            [
                                self.mode,
                                1 if present else 0,
                                self.bx,
                                self.by,
                                self.theta,
                                self.phi,
                                s[0],
                                s[1],
                                s[2],
                                self.kp,
                                self.ki,
                                self.kd,
                                self.tx,
                                self.ty,
                                self.height,
                                self.max_tilt,
                                245.0 if present else 300.0,
                                int((d > 0).sum()),
                                self.ix,
                                self.iy,
                                self.out_alpha,
                                self.d_alpha,
                                self.int_limit,
                                HEIGHT_MIN_MM,
                                HEIGHT_MAX_MM,
                                SERVO_MIN_DEG,
                                SERVO_MAX_DEG,
                                0,  # orbit_settling：demo 不模擬收斂階段。
                                orbit_angle_deg,
                                self.delay[0],
                                self.delay[1],
                                self.delay[2],
                                self.ball_source,
                            ],
                        )
                    )
            self.tel.push_data(n, d, cx, cy)
            if stat:
                self.tel.push_stat(stat)
            time.sleep(max(0.0, dt - (time.time() - t0)))


# --------------------------------------------------------------------------
# OpenGL 2D 繪圖
# --------------------------------------------------------------------------

# 配色：中性灰階 + 單一強調色，僅在警示時使用紅色。
BG = (15, 16, 19)
CARD = (24, 26, 31)
CARD_HI = (36, 39, 47)
HAIR = (44, 48, 58)
TEXT = (238, 240, 244)
DIM = (125, 131, 144)
ACCENT = (86, 156, 255)
DANGER = (255, 99, 99)
# 熱圖上的球位置圈與目標點十字另外挑跟藍→白熱圖色階（dist_color() 的
# stops 本身就包含 ACCENT 跟接近 TEXT 的近白色）差很多色相的顏色，否則球/
# 目標疊在對應距離的格子上時會跟背景融在一起看不清楚，不跟著整體「中性
# 灰階＋單一強調色」的原則走。
BALL_COLOR = (255, 149, 43)  # 暖橙色：跟熱圖的深藍～近白都有明顯對比。
TARGET_COLOR = (217, 90, 255)  # 紫紅色：跟球的橙色、熱圖的藍色都能區分。

VS_COLOR = """
#version 330
uniform vec2 u_res;
in vec2 in_pos;
in vec4 in_col;
out vec4 v_col;
void main() {
    vec2 p = in_pos / u_res * 2.0 - 1.0;
    gl_Position = vec4(p.x, -p.y, 0.0, 1.0);
    v_col = in_col;
}
"""
FS_COLOR = """
#version 330
in vec4 v_col;
out vec4 f_col;
void main() { f_col = v_col; }
"""
VS_TEX = """
#version 330
uniform vec2 u_res;
in vec2 in_pos;
in vec2 in_uv;
out vec2 v_uv;
void main() {
    vec2 p = in_pos / u_res * 2.0 - 1.0;
    gl_Position = vec4(p.x, -p.y, 0.0, 1.0);
    v_uv = in_uv;
}
"""
FS_TEX = """
#version 330
uniform sampler2D tex;
uniform vec4 u_tint;
in vec2 v_uv;
out vec4 f_col;
void main() {
    float a = texture(tex, v_uv).a;
    f_col = vec4(u_tint.rgb, u_tint.a * a);
}
"""


def rgba(c, a=1.0):
    return (c[0] / 255.0, c[1] / 255.0, c[2] / 255.0, a)


def find_font_paths():
    """回傳 (一般, 粗體) 字型路徑，優先選有中文字形的字型。"""
    regular = [
        "C:/Windows/Fonts/msjh.ttc",
        "C:/Windows/Fonts/msyh.ttc",
        "/System/Library/Fonts/PingFang.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
    ]
    bold = [
        "C:/Windows/Fonts/msjhbd.ttc",
        "C:/Windows/Fonts/msyhbd.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    ]
    reg = next((p for p in regular if os.path.exists(p)), None)
    if reg is None:
        reg = pygame.font.match_font(
            "microsoftjhenghei,microsoftyahei,notosanscjktc,simsun,arial"
        )
    return reg, next((p for p in bold if os.path.exists(p)), None) or reg


class Renderer:
    """批次繪製色塊、線條與圓；文字轉成貼圖後以 OpenGL 繪出。"""

    CACHE_LIMIT = 4000  # 文字貼圖快取上限（每幀開頭檢查，約數十 MB 顯示記憶體）。

    def __init__(self, ctx):
        self.ctx = ctx
        self.prog = ctx.program(vertex_shader=VS_COLOR, fragment_shader=FS_COLOR)
        self.tprog = ctx.program(vertex_shader=VS_TEX, fragment_shader=FS_TEX)
        self.tvbo = ctx.buffer(reserve=6 * 4 * 4, dynamic=True)
        self.tvao = ctx.vertex_array(
            self.tprog, [(self.tvbo, "2f 2f", "in_pos", "in_uv")]
        )
        self.verts = []
        self.texts = []
        self.tex_cache = {}
        self.fonts = {}
        self.font_reg, self.font_bold = find_font_paths()
        self.size = (1, 1)
        ctx.enable(moderngl.BLEND)
        ctx.blend_func = moderngl.SRC_ALPHA, moderngl.ONE_MINUS_SRC_ALPHA

    def begin(self, w, h):
        self.size = (w, h)
        self.ctx.viewport = (0, 0, w, h)
        self.ctx.clear(*rgba(BG))
        self.verts.clear()
        self.texts.clear()
        # 只在幀開頭整理快取；繪製途中釋放貼圖會讓本幀已排入的文字失效。
        if len(self.tex_cache) > self.CACHE_LIMIT:
            for tex, _, _ in self.tex_cache.values():
                tex.release()
            self.tex_cache.clear()

    def _tri(self, pts, col):
        for x, y in pts:
            self.verts.extend((x, y, *col))

    def rect(self, x, y, w, h, col, a=1.0):
        self._tri(
            [(x, y), (x + w, y), (x, y + h), (x + w, y), (x + w, y + h), (x, y + h)],
            rgba(col, a),
        )

    def rrect(self, x, y, w, h, r, col, a=1.0):
        """圓角矩形。"""
        r = min(r, w / 2, h / 2)
        if r < 0.75:
            self.rect(x, y, w, h, col, a)
            return
        self.rect(x + r, y, w - 2 * r, h, col, a)
        self.rect(x, y + r, r, h - 2 * r, col, a)
        self.rect(x + w - r, y + r, r, h - 2 * r, col, a)
        c = rgba(col, a)
        corners = (
            (x + r, y + r, math.pi),
            (x + w - r, y + r, 1.5 * math.pi),
            (x + w - r, y + h - r, 0.0),
            (x + r, y + h - r, 0.5 * math.pi),
        )
        for cx, cy, a0 in corners:
            for i in range(4):
                t0 = a0 + (math.pi / 2) * i / 4
                t1 = a0 + (math.pi / 2) * (i + 1) / 4
                self._tri(
                    [
                        (cx, cy),
                        (cx + r * math.cos(t0), cy + r * math.sin(t0)),
                        (cx + r * math.cos(t1), cy + r * math.sin(t1)),
                    ],
                    c,
                )

    def line(self, x1, y1, x2, y2, t, col, a=1.0):
        dx, dy = x2 - x1, y2 - y1
        ln = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / ln * t / 2, dx / ln * t / 2
        self._tri(
            [
                (x1 + nx, y1 + ny),
                (x1 - nx, y1 - ny),
                (x2 + nx, y2 + ny),
                (x2 + nx, y2 + ny),
                (x1 - nx, y1 - ny),
                (x2 - nx, y2 - ny),
            ],
            rgba(col, a),
        )

    def circle(self, cx, cy, r, col, a=1.0, seg=32):
        c = rgba(col, a)
        for i in range(seg):
            a0, a1 = 2 * math.pi * i / seg, 2 * math.pi * (i + 1) / seg
            self._tri(
                [
                    (cx, cy),
                    (cx + r * math.cos(a0), cy + r * math.sin(a0)),
                    (cx + r * math.cos(a1), cy + r * math.sin(a1)),
                ],
                c,
            )

    def ring(self, cx, cy, r, t, col, a=1.0, seg=40):
        c = rgba(col, a)
        ri, ro = r - t / 2, r + t / 2

        def pt(rr, aa):
            return (cx + rr * math.cos(aa), cy + rr * math.sin(aa))

        for i in range(seg):
            a0, a1 = 2 * math.pi * i / seg, 2 * math.pi * (i + 1) / seg
            self._tri(
                [
                    pt(ri, a0),
                    pt(ro, a0),
                    pt(ro, a1),
                    pt(ri, a0),
                    pt(ro, a1),
                    pt(ri, a1),
                ],
                c,
            )

    def arrow(self, x1, y1, x2, y2, t, col, head, a=1.0):
        ang = math.atan2(y2 - y1, x2 - x1)
        bx, by = x2 - head * math.cos(ang), y2 - head * math.sin(ang)
        self.line(x1, y1, bx, by, t, col, a)
        w = head * 0.55
        nx, ny = -math.sin(ang) * w, math.cos(ang) * w
        self._tri([(x2, y2), (bx + nx, by + ny), (bx - nx, by - ny)], rgba(col, a))

    def font(self, size, bold=False):
        size = max(8, round(size))
        key = (size, bold)
        if key not in self.fonts:
            self.fonts[key] = pygame.font.Font(
                self.font_bold if bold else self.font_reg, size
            )
        return self.fonts[key]

    def measure(self, s, size, bold=False):
        return self.font(size, bold).size(s)

    def text(self, s, x, y, size, col=TEXT, anchor="tl", bold=False, a=1.0):
        """繪製文字並回傳寬度。anchor 第一字為垂直 t/m/b，第二字為水平 l/c/r。"""
        s = s.replace("\x00", "")
        if not s:
            return 0
        f = self.font(size, bold)
        key = (s, round(size), bold)
        ent = self.tex_cache.get(key)
        if ent is None:
            surf = f.render(s, True, (255, 255, 255))
            w, h = surf.get_size()
            tex = self.ctx.texture((w, h), 4, pygame.image.tostring(surf, "RGBA"))
            tex.filter = (moderngl.LINEAR, moderngl.LINEAR)
            ent = self.tex_cache[key] = (tex, w, h)
        tex, w, h = ent
        if anchor[1] == "c":
            x -= w / 2
        elif anchor[1] == "r":
            x -= w
        if anchor[0] == "m":
            y -= h / 2
        elif anchor[0] == "b":
            y -= h
        self.texts.append((tex, round(x), round(y), w, h, rgba(col, a)))
        return w

    def flush(self):
        w, h = self.size
        if self.verts:
            data = np.array(self.verts, dtype="f4")
            vbo = self.ctx.buffer(data.tobytes())
            vao = self.ctx.vertex_array(self.prog, [(vbo, "2f 4f", "in_pos", "in_col")])
            self.prog["u_res"].value = (w, h)
            vao.render(moderngl.TRIANGLES)
            vao.release()
            vbo.release()
            self.verts.clear()
        for tex, x, y, tw, th, col in self.texts:
            q = np.array(
                [
                    x,
                    y,
                    0,
                    0,
                    x + tw,
                    y,
                    1,
                    0,
                    x,
                    y + th,
                    0,
                    1,
                    x + tw,
                    y,
                    1,
                    0,
                    x + tw,
                    y + th,
                    1,
                    1,
                    x,
                    y + th,
                    0,
                    1,
                ],
                dtype="f4",
            )
            self.tvbo.write(q.tobytes())
            tex.use(0)
            self.tprog["tex"].value = 0
            self.tprog["u_res"].value = (w, h)
            self.tprog["u_tint"].value = col
            self.tvao.render(moderngl.TRIANGLES)
        self.texts.clear()


# --------------------------------------------------------------------------
# 立即模式 UI
# --------------------------------------------------------------------------


class UI:
    """立即模式的按鈕與數值調整元件，每幀重新建立。"""

    def __init__(self, r):
        self.r = r
        self.mouse = (-1, -1)
        self.down = False
        self.clicks = []
        self.wheel = 0
        self.hint = None
        self.press_id = None
        self.next_rep = 0.0
        self.s = 1.0

    def inside(self, rect, pos=None):
        x, y, w, h = rect
        px, py = pos if pos else self.mouse
        return x <= px < x + w and y <= py < y + h

    def button(
        self,
        bid,
        rect,
        label,
        size,
        hint=None,
        active=False,
        enabled=True,
        repeat=False,
    ):
        """繪製按鈕，本幀被點擊（或按住連發）時回傳 True。"""
        hover = enabled and self.inside(rect)
        if hover and hint:
            self.hint = hint
        fired = False
        if enabled:
            for c in self.clicks:
                if self.inside(rect, c):
                    fired = True
                    self.press_id, self.next_rep = bid, time.time() + 0.4
            if (
                repeat
                and self.down
                and self.press_id == bid
                and hover
                and time.time() >= self.next_rep
            ):
                fired = True
                self.next_rep = time.time() + 0.1
        x, y, w, h = rect
        if active:
            col = ACCENT
        elif not enabled:
            col = CARD
        else:
            col = HAIR if hover else CARD_HI
        self.r.rrect(x, y, w, h, 6 * self.s, col)
        txt = (BG if active else TEXT) if enabled else DIM
        self.r.text(label, x + w / 2, y + h / 2, size, txt, "mc", bold=active)
        return fired

    def stepper(self, sid, rect, label, value, size, hint, enabled=True):
        """標籤 / 數值 / [-] [+]；滑鼠滾輪放在該列也可調整。回傳步數。"""
        r = self.r
        x, y, w, h = rect
        delta = 0
        r.text(label, x, y + h / 2, size, DIM, "ml")
        r.text(
            value,
            x + w - 2 * h - 12 * self.s,
            y + h / 2,
            size,
            TEXT if enabled else DIM,
            "mr",
            bold=True,
        )
        if self.button(
            sid + "-",
            (x + w - 2 * h - 4 * self.s, y, h, h),
            "-",
            size * 1.1,
            hint,
            enabled=enabled,
            repeat=True,
        ):
            delta -= 1
        if self.button(
            sid + "+",
            (x + w - h, y, h, h),
            "+",
            size * 1.1,
            hint,
            enabled=enabled,
            repeat=True,
        ):
            delta += 1
        if enabled and self.inside(rect):
            self.hint = hint
            delta += int(self.wheel)
        return delta


def wrap_text(r, text, size, max_w):
    """依像素寬度換行（中文逐字、標點不置於行首）。"""
    no_lead = "。，、；：！？）」』,.;:!?)"
    lines = []
    for para in text.split("\n"):
        cur = ""
        for ch in para:
            if r.measure(cur + ch, size)[0] > max_w and cur and ch not in no_lead:
                lines.append(cur)
                cur = ch
            else:
                cur += ch
        lines.append(cur)
    return lines


def dist_color(d, lo, hi):
    """距離色階：lo 到 hi 之間近為亮、遠為暗的單色漸層。"""
    if d <= 0:
        return (20, 22, 26)
    t = 1.0 - min(max((d - lo) / (hi - lo), 0), 1)
    stops = [(26, 34, 52), (44, 82, 148), ACCENT, (232, 242, 255)]
    pos = t * (len(stops) - 1)
    i = min(int(pos), len(stops) - 2)
    f = pos - i
    return tuple(
        int(stops[i][k] + (stops[i + 1][k] - stops[i][k]) * f) for k in range(3)
    )


def platform_mm_to_grid(px, py, dist_mm, n):
    """把平台座標（mm，盤面中心原點）換算回感測器格點座標，供熱圖畫目標點。

    是 src/main.cpp 的 sensorToPlatform() 與 lib/BallPositionEstimator 的
    gridToMm() 的反運算：先轉回感測器座標（反旋轉、反翻轉），再用目前量到的
    距離把 mm 換算成格點（跟估測器一樣假設整顆球在同一個距離平面上，只是近似）。
    距離無效時回傳 None。
    """
    if dist_mm is None or dist_mm <= 0 or n <= 0:
        return None
    r = math.radians(SENSOR_ROTATION_DEG)
    fx = px * math.cos(r) + py * math.sin(r)
    fy = -px * math.sin(r) + py * math.cos(r)
    sx = -fx if SENSOR_FLIP_X else fx
    sy = -fy if SENSOR_FLIP_Y else fy
    pitch_deg = TOF_FOV_DEG / n
    gx = math.degrees(math.atan2(sx, dist_mm)) / pitch_deg + (n - 1) / 2.0
    gy = math.degrees(math.atan2(sy, dist_mm)) / pitch_deg + (n - 1) / 2.0
    return gx, gy


HINTS = {
    "res4": "4×4 解析度，60 Hz。更新快、格子少，適合高速控制。\n指令：4（快捷鍵 4）",
    "res8": "8×8 解析度，15 Hz。格子多、位置較精細，但更新慢。\n指令：8（快捷鍵 8）",
    "auto": "恢復 PID 自動平衡並清除積分。下過 t / l / a 之後必須按這個才會繼續自動控制。\n指令：r（快捷鍵 R）",
    "level": "平台回水平並暫停自動控制，校正伺服時使用。\n指令：l（快捷鍵 L）",
    "kp": "比例增益 Kp（度/mm）：球偏離越遠，平台傾越多。太大會震盪，太小反應慢。滾輪或按住 +/- 可連續調整。\n指令：p kp ki kd",
    "ki": "積分增益 Ki（度/(mm·s)）：消除穩態誤差，太大會越晃越大。調整時會清除積分。\n指令：p kp ki kd",
    "kd": "微分增益 Kd（度/(mm/s)）：依球速度提供阻尼以抑制震盪，雜訊大時不宜太大。\n指令：p kp ki kd",
    "out_alpha": "輸出低通 α（0~1）：1 = 不濾波，越小輸出越平滑但反應越慢。\n指令：f 輸出α D的α 積分上限",
    "d_alpha": "微分項低通 α（0~1）：1 = 不濾波，越小越能抑制微分雜訊但延遲越大。\n指令：f 輸出α D的α 積分上限",
    "int_limit": "積分項貢獻的傾角上限（度）：防止積分過大造成越晃越大，0 = 關閉積分。\n指令：f 輸出α D的α 積分上限",
    "filt_step": "濾波與積分上限每次調整的步進（0.01 / 0.05 / 0.1 / 0.5），按一下切換。",
    "tx": "目標點 X（mm，盤面中心為原點）：球要停的位置。\n指令：g x y",
    "ty": "目標點 Y（mm，盤面中心為原點）：球要停的位置。\n指令：g x y",
    "center": "把目標點設回盤面中心 (0, 0)。\n指令：g 0 0",
    "height": "平台中心高度（mm）。會改變最大傾角，超出機構範圍會被韌體拒絕。\n指令：h 高度",
    "sv": "伺服實際輸出角度（不含 offset 運算）。調整會切換為「直接角度」模式、暫停自動平衡（按 R 恢復）。滾輪或按住 +/- 可連續調整。\n指令：d a1 a2 a3",
    "step": "每次調整伺服角度的步進（0.5° / 1° / 2°），按一下切換。",
    "pid_step": "Kp / Ki / Kd 每次調整的步進（0.001 / 0.01 / 0.1），按一下切換。",
    "target_step": "目標點與平台高度每次調整的步進（0.1 / 0.5 / 1 / 2 / 5 mm），按一下切換。",
    "origin": "把目前三顆伺服的角度寫入為平台水平的原點（存進 ESP32，斷電保留）。請先把平台調到實際水平；需在「直接角度」模式且 PCA9685 有連線。為避免誤按，3 秒內要再按一次確認。\n指令：o",
    "origin_reset": "還原為 Config.h 的預設原點，並清除 ESP32 已儲存的值。\n指令：o r",
    "delay": "v（高度振盪）與 j（閉迴路彈跳）送出指令前，讓這顆伺服延遲這麼久才送出，用來補償三顆伺服實際反應速度不同造成的不同步——哪顆動作比較快，就調大它的延遲去等比較慢的那顆。索引為腳 1/2/3（跟 model[]/servoCal[] 用的腳序一致，不是 PCA9685 channel 編號）。滾輪或按住 +/- 可連續調整。\n指令：y 腳1延遲 腳2延遲 腳3延遲",
    "delay_step": "馬達延遲每次調整的步進（5 / 10 / 25 / 50 ms），按一下切換。",
    "cmd": "直接輸入韌體指令，Enter 送出。例：s 顯示狀態、? 說明、c 1 90 1 0 校正伺服。快捷鍵 /",
    "log": "滑鼠滾輪或拖曳右側拉桿可回看歷史訊息（最多 200 筆），輸入 ? 可印出完整指令說明。",
}
DEFAULT_HINT = (
    "滑鼠移到按鈕或數值上會顯示說明。\n"
    "4 / 8 解析度　R 自動平衡　L 回水平\n"
    "C 切換鏡頭/紅外線來源（需 --camera）\n/ 輸入指令　F11 全螢幕　Esc 離開"
)


class App:
    """主視窗：處理輸入事件並繪製整個介面。"""

    def __init__(
        self,
        link,
        tel,
        size,
        gpu_info,
        snapshot=None,
        frames=0,
        camera=None,
        camera_rate=30.0,
    ):
        pygame.init()
        pygame.display.set_caption("平衡球平台監控")
        pygame.display.gl_set_attribute(pygame.GL_MULTISAMPLEBUFFERS, 1)
        pygame.display.gl_set_attribute(pygame.GL_MULTISAMPLESAMPLES, 4)
        self.size = size
        pygame.display.set_mode(
            size, pygame.OPENGL | pygame.DOUBLEBUF | pygame.RESIZABLE, vsync=1
        )
        self.ctx = moderngl.create_context()
        self.gl_renderer = self.ctx.info["GL_RENDERER"]
        self.gpu_info = gpu_info
        self.r = Renderer(self.ctx)
        self.ui = UI(self.r)
        self.link, self.tel = link, tel
        self.snapshot, self.frames = snapshot, frames
        self.running = True
        self.fullscreen = False
        self.cmd_text, self.cmd_focus = "", False
        self.ov = {}
        self.servo_step = 0.5
        self.pid_step = 0.01
        self.filt_step = 0.05
        self.target_step = 1.0
        self.delay_step = 10.0
        self.origin_armed_until = 0.0
        self.log_scroll = 0  # 從最新訊息往上捲動的行數，0 = 貼底顯示最新。
        self.log_drag = False
        # 換行結果快取：(原始訊息, 換行寬度) -> 換行後的多行列表。log 最多
        # 200 筆，每筆文字固定不變，只有「新出現的訊息」或「卡片寬度改變」
        # 需要重新呼叫 wrap_text()（逐字呼叫字型量寬，不便宜）；其餘沿用
        # 上一幀的結果。每幀重建成只含目前 log 內容的新 dict，捲出 200 筆
        # 視窗之外的舊訊息會自然被丟棄，不會無限增長。
        self.log_wrap_cache = {}
        self.s = 1.0
        # 閉迴路球繞圈（q 指令）瞬時目標點：韌體不會把這個算出來的點送回
        # STAT（只有圓心 tx/ty），所以 GUI 自己依送出的半徑/週期/時間重算，
        # 畫在熱圖上給使用者對照。orbit_t0 為 None 表示還沒送過 q。
        self.orbit_radius, self.orbit_period, self.orbit_t0 = 20.0, 3.0, None
        # 鏡頭球位置追蹤（CameraWorker，--camera 時才有）：camera_active 是
        # GUI 本地的「目前是否在送 e 指令」開關（C 鍵切換），跟韌體實際回報
        # 的 STAT ball_source 是兩回事——這個開關決定要不要送，STAT 的欄位
        # 是韌體收到後的狀態，兩者正常情況下很快就會一致。camera_last_send
        # 節流送出頻率，不要超過韌體能處理、也不要洗爆序列埠頻寬。
        self.camera = camera
        self.camera_active = False
        self.camera_min_interval = 1.0 / camera_rate if camera_rate > 0 else 0.0
        self.camera_last_send = 0.0

    # --- 設定值 ---
    def limit(self, key, stat, fallback):
        """回傳韌體回報的上下限；還沒收到 STAT 時用後備值。"""
        if stat and key in stat:
            v = stat[key]
            if v is not None:
                return float(v)
        return fallback

    def val(self, key, stat):
        """回傳設定值；剛送出的值會暫時覆蓋，避免連點時讀到舊遙測。"""
        o = self.ov.get(key)
        if o and time.time() < o[1]:
            return o[0]
        return stat[key] if stat else None

    def set_ov(self, key, v):
        self.ov[key] = (v, time.time() + 0.6)

    def send_pid(self, stat, **chg):
        v = {k: self.val(k, stat) for k in ("kp", "ki", "kd")}
        v.update(chg)
        for k, x in v.items():
            self.set_ov(k, x)
        self.link.send(f"p {v['kp']:.4f} {v['ki']:.4f} {v['kd']:.4f}")

    def send_filter(self, stat, **chg):
        keys = ("out_alpha", "d_alpha", "int_limit")
        v = {k: self.val(k, stat) for k in keys}
        v.update(chg)
        for k, x in v.items():
            self.set_ov(k, x)
        self.link.send(
            f"f {v['out_alpha']:.3f} {v['d_alpha']:.3f} {v['int_limit']:.3f}"
        )

    def send_motor_delay(self, stat, **chg):
        keys = ("bdelay1", "bdelay2", "bdelay3")
        v = {k: self.val(k, stat) for k in keys}
        v.update(chg)
        for k, x in v.items():
            self.set_ov(k, x)
        self.link.send(f"y {v['bdelay1']:.0f} {v['bdelay2']:.0f} {v['bdelay3']:.0f}")

    def send_target(self, tx, ty):
        self.set_ov("tx", tx)
        self.set_ov("ty", ty)
        self.link.send(f"g {tx:.1f} {ty:.1f}")

    def note_orbit_cmd(self, cmd):
        """從指令輸入框打的 q 指令記下半徑/週期/起始時間，用來在熱圖畫瞬時目標點。

        韌體的 orbitStartMs 是在指令被接受那一刻用 millis() 設的，這裡用送出
        當下的 time.time() 近似；指令若被韌體拒絕（超出範圍），畫出來的目標點
        會跟實際行為不符，但模式顯示仍以 STAT 的 mode 為準，不會在非繞圈模式
        下誤畫。只看半徑/週期（第 2、3 個字），q 後面的修正模式/前饋增益/
        徑向與切向增益等可選參數不影響這裡畫的圓，忽略即可。
        """
        p = cmd.split()
        if len(p) >= 3 and p[0].lower() == "q":
            try:
                radius, period = float(p[1]), float(p[2])
            except ValueError:
                return
            if 0 < radius <= ORBIT_MAX_RADIUS_MM and period >= ORBIT_MIN_PERIOD_S:
                self.orbit_radius, self.orbit_period = radius, period
                self.orbit_t0 = time.time()

    # --- 事件 ---
    def handle_events(self):
        ui = self.ui
        ui.clicks, ui.wheel = [], 0
        for e in pygame.event.get():
            if e.type == pygame.QUIT:
                self.running = False
            elif e.type == pygame.MOUSEBUTTONDOWN and e.button == 1:
                ui.clicks.append(e.pos)
                ui.down = True
            elif e.type == pygame.MOUSEBUTTONUP and e.button == 1:
                ui.down = False
                ui.press_id = None
            elif e.type in (pygame.WINDOWFOCUSLOST, pygame.WINDOWLEAVE):
                # 放開滑鼠的事件可能送不到視窗，避免按住連發卡住。
                ui.down = False
                ui.press_id = None
            elif e.type == pygame.MOUSEWHEEL:
                ui.wheel += e.y
            elif e.type == pygame.KEYDOWN:
                self.handle_key(e)
        ui.mouse = pygame.mouse.get_pos()

    def handle_key(self, e):
        if self.cmd_focus:
            if e.key in (pygame.K_RETURN, pygame.K_KP_ENTER):
                cmd = self.cmd_text.strip()
                if cmd:
                    self.note_orbit_cmd(cmd)
                    self.link.send(cmd)
                self.cmd_text, self.cmd_focus = "", False
            elif e.key == pygame.K_ESCAPE:
                self.cmd_text, self.cmd_focus = "", False
            elif e.key == pygame.K_BACKSPACE:
                self.cmd_text = self.cmd_text[:-1]
            elif e.unicode and e.unicode.isprintable():
                self.cmd_text += e.unicode
            return
        k = e.key
        if k == pygame.K_ESCAPE:
            self.running = False
        elif k in (pygame.K_4, pygame.K_KP4):
            self.link.send("4")
        elif k in (pygame.K_8, pygame.K_KP8):
            self.link.send("8")
        elif k == pygame.K_r:
            self.link.send("r")
        elif k == pygame.K_l:
            self.link.send("l")
        elif k == pygame.K_c and self.camera is not None:
            self.camera_active = not self.camera_active
            self.link.send("i cam" if self.camera_active else "i ir")
        elif k in (pygame.K_SLASH, pygame.K_KP_DIVIDE):
            self.cmd_focus = True
        elif k == pygame.K_F11:
            self.fullscreen = not self.fullscreen
            flags = pygame.OPENGL | pygame.DOUBLEBUF
            flags |= pygame.FULLSCREEN if self.fullscreen else pygame.RESIZABLE
            pygame.display.set_mode(
                (0, 0) if self.fullscreen else self.size, flags, vsync=1
            )

    # --- 版面元件 ---
    def card(self, x, y, w, h, title):
        """繪製卡片並回傳內容起點的 y。"""
        s = self.s
        self.r.rrect(x, y, w, h, 10 * s, CARD)
        self.r.text(title, x + 14 * s, y + 11 * s, 11.5 * s, DIM, "tl", bold=True)
        return y + 34 * s

    def row(self, x, y, w, label, value, col=TEXT):
        s = self.s
        self.r.text(label, x, y, 12.5 * s, DIM, "tl")
        self.r.text(value, x + w, y, 12.5 * s, col, "tr", bold=True)
        return y + 21 * s

    # --- 左側：資料流 ---
    def left_panel(self, d, x, w):
        r, s = self.r, self.s
        stat = d["stat"]
        pad = 14 * s
        bx, iw = x + pad, w - 2 * pad
        ix, iiw = bx + 14 * s, iw - 28 * s
        y = 14 * s
        r.text("Ball Balancer", bx, y, 17 * s, TEXT, "tl", bold=True)
        col = ACCENT if d["connected"] else DANGER
        r.circle(bx + iw - 4 * s, y + 11 * s, 4 * s, col)
        r.text(d["status"], bx + iw - 14 * s, y + 3 * s, 11.5 * s, DIM, "tr")
        y += 40 * s

        present = bool(stat and stat["present"])
        n = d["n"]
        has = stat is not None

        def card_rows(title, rows):
            nonlocal y
            h = 34 * s + len(rows) * 21 * s + 10 * s
            yy = self.card(bx, y, iw, h, title)
            for lab, val in rows:
                yy = self.row(ix, yy, iiw, lab, val)
            y += h + 10 * s

        card_rows(
            "01  感測器",
            [
                ("解析度", f"{n}×{n}" if n else "—"),
                ("更新率", f"{d['fps']:.1f} Hz"),
                ("有效區域", f"{int(stat['zones'])} / {n * n}" if has and n else "—"),
                ("平均距離", f"{stat['dist']:.0f} mm" if has else "—"),
            ],
        )
        card_rows(
            "02  球位置",
            [
                (
                    "來源",
                    ("鏡頭" if stat["ball_source"] > 0.5 else "紅外線陣列")
                    if has
                    else "—",
                ),
                ("偵測", "有球" if present else "無球"),
                ("格點", f"({d['cx']:.2f}, {d['cy']:.2f})" if present else "—"),
                (
                    "位置 (mm)",
                    f"({stat['x']:+.1f}, {stat['y']:+.1f})" if present else "—",
                ),
                (
                    "離中心",
                    f"{math.hypot(stat['x'], stat['y']):.1f} mm" if present else "—",
                ),
            ],
        )

        if has:
            tx, ty = self.val("tx", stat), self.val("ty", stat)
            ex, ey = stat["x"] - tx, stat["y"] - ty
            pid_rows = [
                ("目標 (mm)", f"({tx:+.1f}, {ty:+.1f})"),
                ("誤差 (mm)", f"({ex:+.1f}, {ey:+.1f})" if present else "—"),
                ("積分", f"({stat['int_x']:+.1f}, {stat['int_y']:+.1f})"),
                ("輸出 傾角 θ", f"{stat['theta']:.2f}°"),
                ("輸出 方向 φ", f"{stat['phi']:.1f}°"),
            ]
        else:
            pid_rows = [
                (k, "—")
                for k in (
                    "目標 (mm)",
                    "誤差 (mm)",
                    "積分",
                    "輸出 傾角 θ",
                    "輸出 方向 φ",
                )
            ]
        h = 34 * s + 5 * 21 * s + 22 * s
        yy = self.card(bx, y, iw, h, "03  PID  (mm → 度)")
        for lab, val in pid_rows:
            yy = self.row(ix, yy, iiw, lab, val)
        if has:
            frac = min(stat["theta"] / max(stat["max_tilt"], 1e-3), 1.0)
            r.rrect(ix, yy + 2 * s, iiw, 5 * s, 2.5 * s, BG)
            if frac > 0.01:
                r.rrect(
                    ix,
                    yy + 2 * s,
                    iiw * frac,
                    5 * s,
                    2.5 * s,
                    DANGER if frac > 0.9 else ACCENT,
                )
        y += h + 10 * s

        h = 34 * s + 3 * 28 * s + 4 * s
        yy = self.card(bx, y, iw, h, "04  伺服角度")
        for i in range(3):
            ang = stat[f"s{i + 1}"] if has else None
            r.text(f"腳 {i + 1}  CH{SERVO_CHANNELS[i]}", ix, yy, 12.5 * s, DIM, "tl")
            r.text(
                f"{ang:.1f}°" if ang is not None else "—",
                ix + iiw,
                yy,
                12.5 * s,
                TEXT,
                "tr",
                bold=True,
            )
            r.rrect(ix, yy + 19 * s, iiw, 4 * s, 2 * s, BG)
            if ang is not None:
                slo = self.limit("servo_min", stat, SERVO_MIN_DEG)
                shi = self.limit("servo_max", stat, SERVO_MAX_DEG)
                f = (ang - slo) / (shi - slo) if shi > slo else 0.0
                r.rrect(
                    ix,
                    yy + 19 * s,
                    max(iiw * min(max(f, 0), 1), 4 * s),
                    4 * s,
                    2 * s,
                    DANGER if f < 0.04 or f > 0.96 else ACCENT,
                )
            yy += 28 * s
        y += h + 12 * s

        mode = (
            MODE_NAMES[int(stat["mode"])]
            if has and 0 <= int(stat["mode"]) < len(MODE_NAMES)
            else "—"
        )
        r.text(f"模式  {mode}", bx, y, 12.5 * s, TEXT, "tl", bold=True)

        # 顯卡資訊（左下角）
        gy = self.h - 14 * s
        renderer = self.gl_renderer
        if self.gpu_warning():
            r.text(
                "使用內顯繪圖，可用 --gpu high 改用獨顯", bx, gy, 11 * s, DANGER, "bl"
            )
            gy -= 15 * s
        r.text(f"GPU  {renderer}", bx, gy, 11 * s, DIM, "bl")

    def gpu_warning(self):
        return is_integrated(self.gl_renderer) and any(
            not is_integrated(g) for g in self.gpu_info.get("all", [])
        )

    # --- 中間：熱圖 ---
    def center(self, d, x0, x1, h):
        r, s, ui = self.r, self.s, self.ui
        n, stat = d["n"], d["stat"]
        r.text("VL53L7CX  距離圖", x0, 18 * s, 13 * s, DIM, "tl", bold=True)
        min_log_h = 112 * s  # 熱圖可以縮到多小，留給下方韌體訊息卡片的保底高度。
        y0 = 46 * s
        y1 = h - min_log_h - 54 * s
        side = max(min(x1 - x0, y1 - y0), 40)
        gx0, gy0 = x0 + (x1 - x0 - side) / 2, y0
        grid = d["dist"][:n, :n]
        valid = grid[grid > 0]
        lo = float(valid.min()) if valid.size else 0.0
        hi = max(float(valid.max()) if valid.size else 0.0, lo + MIN_SPAN_MM)
        if n:
            cell = side / n
            gap = max(2.0, 3 * s)
            for yy in range(n):
                for xx in range(n):
                    dv = d["dist"][yy, xx]
                    px, py = gx0 + xx * cell, gy0 + yy * cell
                    r.rrect(
                        px + gap / 2,
                        py + gap / 2,
                        cell - gap,
                        cell - gap,
                        4 * s,
                        dist_color(dv, lo, hi),
                    )
                    if cell >= 26 * s:
                        bright = dv > 0 and dist_color(dv, lo, hi)[2] > 200
                        r.text(
                            f"{int(dv)}" if dv > 0 else "–",
                            px + 9 * s,
                            py + 8 * s,
                            min(cell * 0.18, 15 * s),
                            BG if bright else (TEXT if dv > 0 else DIM),
                            "tl",
                        )
            cx, cy = gx0 + side / 2, gy0 + side / 2
            r.line(cx - 9 * s, cy, cx + 9 * s, cy, 1.2, TEXT, 0.35)
            r.line(cx, cy - 9 * s, cx, cy + 9 * s, 1.2, TEXT, 0.35)
            if stat and stat["theta"] > 0.05:
                L = (
                    side * 0.36 * min(stat["theta"] / max(stat["max_tilt"], 1e-3), 1)
                    + 10 * s
                )
                # phi 是平台座標，熱圖是感測器座標，所以反向套用旋轉與翻轉。
                ph = math.radians(stat["phi"] - SENSOR_ROTATION_DEG)
                ax, ay = math.cos(ph), math.sin(ph)
                if SENSOR_FLIP_X:
                    ax = -ax
                if SENSOR_FLIP_Y:
                    ay = -ay
                r.arrow(
                    cx,
                    cy,
                    cx + L * ax,
                    cy + L * ay,
                    3 * s,
                    TEXT,
                    12 * s,
                    0.9,
                )
            if d["cx"] >= 0:
                bx = gx0 + (d["cx"] + 0.5) * cell
                by = gy0 + (d["cy"] + 0.5) * cell
                r.ring(bx, by, max(cell * 0.17, 7 * s), 3 * s, BALL_COLOR)
            if stat and int(stat["mode"]) in (0, 5) and stat.get("dist", 0) > 0:
                tgx, tgy = stat["tx"], stat["ty"]
                if int(stat["mode"]) == 5:
                    # 韌體直接回報目前用的瞬時角度（STAT 的 orbit_angle），
                    # 不用自己猜時間——韌體下 q 指令後會先收斂到起始點
                    # （角度 0）、到位後才真正開始轉，起始時間點跟起始角度
                    # 都不是「送出指令的那一刻」，用送出時間推算會對不上。
                    # orbit_settling 為真時還在收斂階段，目標就是角度 0 的
                    # 那個固定點（跟下面 ang=0 時算出來的位置一致）。
                    ang = (
                        0.0
                        if stat.get("orbit_settling", 0) >= 0.5
                        else math.radians(stat.get("orbit_angle", 0.0))
                    )
                    tgx += self.orbit_radius * math.cos(ang)
                    tgy += self.orbit_radius * math.sin(ang)
                g = platform_mm_to_grid(tgx, tgy, stat["dist"], n)
                if g and -0.5 <= g[0] <= n - 0.5 and -0.5 <= g[1] <= n - 0.5:
                    tx_px = gx0 + (g[0] + 0.5) * cell
                    ty_px = gy0 + (g[1] + 0.5) * cell
                    rr = max(cell * 0.14, 6 * s)
                    r.ring(tx_px, ty_px, rr, 2.2 * s, TARGET_COLOR, 0.9)
                    r.line(
                        tx_px - rr, ty_px, tx_px + rr, ty_px, 1.4 * s, TARGET_COLOR, 0.9
                    )
                    r.line(
                        tx_px, ty_px - rr, tx_px, ty_px + rr, 1.4 * s, TARGET_COLOR, 0.9
                    )
        else:
            r.rrect(gx0, gy0, side, side, 10 * s, CARD)
            r.text("等待資料…", gx0 + side / 2, gy0 + side / 2, 14 * s, DIM, "mc")

        if n and not valid.size:
            mx, my = gx0 + side / 2, gy0 + side / 2
            r.rrect(
                gx0 + side * 0.08, my - 34 * s, side * 0.84, 68 * s, 10 * s, BG, 0.88
            )
            r.text("沒有有效區域", mx, my - 12 * s, 15 * s, TEXT, "mc", bold=True)
            why = "沒有區域通過距離、訊號強度或狀態碼的篩選"
            r.text(why, mx, my + 12 * s, 12 * s, DIM, "mc")

        ly = gy0 + side + 12 * s
        steps = 60
        for i in range(steps):
            # 由左到右遞增，與下方 lo / hi 標籤的位置一致。
            dv = lo + (hi - lo) * i / (steps - 1)
            r.rect(
                gx0 + side * i / steps,
                ly,
                side / steps + 1,
                6 * s,
                dist_color(dv, lo, hi),
            )
        r.text(f"{lo:.0f} mm", gx0, ly + 10 * s, 11 * s, DIM, "tl")
        r.text(f"{hi:.0f} mm", gx0 + side, ly + 10 * s, 11 * s, DIM, "tr")
        r.text(
            "圓圈：球　箭頭：平台下傾方向　十字：指令目標點",
            gx0 + side / 2,
            ly + 10 * s,
            11 * s,
            DIM,
            "tc",
        )

        # 韌體訊息卡片的高度不再固定：往上長到色階（含 lo/hi 標籤與圖例文字）
        # 正下方，一路填到視窗底部。熱圖受「寬度」限制而縮小時（視窗偏高），
        # 色階下方常留有閒置空間，現在改成被這張卡片吃掉；熱圖受「高度」限制
        # 長滿時則退回 min_log_h 這個保底值，不會壓到熱圖（y1 的計算已經用
        # min_log_h 幫熱圖留好這段空間）。
        log_top = ly + 34 * s  # 色階 (6) + lo/hi 與圖例文字列 (~15) + 間距 (14*s)
        log_h = max(min_log_h - 22 * s, h - log_top - 14 * s)
        ly0 = log_top
        r.rrect(x0, ly0, x1 - x0, log_h, 10 * s, CARD)
        r.text("韌體訊息", x0 + 14 * s, ly0 + 10 * s, 11.5 * s, DIM, "tl", bold=True)
        lh = 15 * s
        body_y, body_h = ly0 + 30 * s, log_h - 38 * s
        rows = max(0, int(body_h // lh))
        log = d["log"]

        log_box = (x0, ly0, x1 - x0, log_h)
        bar_w, bar_pad = 6 * s, 6 * s
        track = (x1 - bar_pad - bar_w, body_y, bar_w, body_h)
        hit = (track[0] - 8 * s, track[1], track[2] + 16 * s, track[3])

        # 原本長度超過 140 字就直接截掉看不到；改成依卡片實際寬度換行，變成
        # 多行顯示（例如指令說明一行放不下時）。換行後的行數跟原始訊息筆數
        # 不再是 1:1，捲動/拉桿都要以換行後的「視覺行」為單位，所以先把全部
        # 訊息展開成 (文字, 顏色) 的視覺行列表再算 total/max_scroll。
        #
        # wrap_text() 逐字呼叫字型量寬，200 筆訊息每幀都重算時間成本很高
        # （實測約 93ms/frame，等於把 FPS 鎖在 10 左右，這正是這次回報的
        # 「渲染阻塞」的根因）；改成查 self.log_wrap_cache，只有真的沒算過
        # 的 (訊息, 寬度) 組合才呼叫 wrap_text()，其餘沿用上一幀結果。
        wrap_w = track[0] - 8 * s - (x0 + 14 * s)
        cache_key_w = round(wrap_w)
        new_cache = {}
        wrapped = []
        for ln in log:
            col = TEXT if ln.startswith(">>") else DIM
            key = (ln, cache_key_w)
            ln_rows = self.log_wrap_cache.get(key)
            if ln_rows is None:
                ln_rows = wrap_text(r, ln, 11.5 * s, wrap_w)
            new_cache[key] = ln_rows
            for row in ln_rows:
                wrapped.append((row, col))
        self.log_wrap_cache = new_cache
        total = len(wrapped)
        max_scroll = max(0, total - rows)

        if ui.inside(log_box):
            ui.hint = HINTS["log"]
            self.log_scroll += int(ui.wheel) * 3
        if max_scroll > 0:
            thumb_h = min(body_h, max(24 * s, body_h * rows / total))
            for c in ui.clicks:
                if ui.inside(hit, c):
                    self.log_drag = True
            if self.log_drag and ui.down:
                rel = (ui.mouse[1] - body_y - thumb_h / 2) / max(body_h - thumb_h, 1e-6)
                self.log_scroll = round((1 - min(max(rel, 0.0), 1.0)) * max_scroll)
            elif not ui.down:
                self.log_drag = False
            self.log_scroll = max(0, min(self.log_scroll, max_scroll))
            thumb_y = body_y + (body_h - thumb_h) * (1 - self.log_scroll / max_scroll)
            r.rrect(*track, bar_w / 2, HAIR)
            r.rrect(
                track[0],
                thumb_y,
                bar_w,
                thumb_h,
                bar_w / 2,
                ACCENT if self.log_drag else CARD_HI,
            )
        else:
            self.log_scroll = 0
            self.log_drag = False

        end = total - self.log_scroll
        start = max(0, end - rows)
        for i, (row, col) in enumerate(wrapped[start:end]):
            r.text(row, x0 + 14 * s, body_y + i * lh, 11.5 * s, col, "tl")

    # --- 右側：控制 ---
    def right_panel(self, d, x, w, h):
        r, s, ui = self.r, self.s, self.ui
        stat = d["stat"]
        ok = stat is not None
        pad = 14 * s
        iw = (w - 3 * pad) / 2
        bx = x + pad
        col2 = x + 2 * pad + iw
        ix, iiw = bx + 14 * s, iw - 28 * s
        rh = 24 * s
        gap = 6 * s
        half = (iiw - 6 * s) / 2
        n = d["n"]
        y = 14 * s
        r.text("控制", bx, y, 17 * s, TEXT, "tl", bold=True)
        y += 40 * s

        h1 = 34 * s + 2 * 30 * s + 4 * s
        yy = self.card(bx, y, iw, h1, "感測器與模式")
        if ui.button(
            "res4",
            (ix, yy, half, 26 * s),
            "4×4  60Hz",
            12.5 * s,
            HINTS["res4"],
            active=(n == 4),
        ):
            self.link.send("4")
        if ui.button(
            "res8",
            (ix + half + 6 * s, yy, half, 26 * s),
            "8×8  15Hz",
            12.5 * s,
            HINTS["res8"],
            active=(n == 8),
        ):
            self.link.send("8")
        yy += 30 * s
        if ui.button(
            "auto",
            (ix, yy, half, 26 * s),
            "自動平衡",
            12.5 * s,
            HINTS["auto"],
            active=bool(ok and stat["mode"] == 0),
        ):
            self.link.send("r")
        if ui.button(
            "level",
            (ix + half + 6 * s, yy, half, 26 * s),
            "回水平",
            12.5 * s,
            HINTS["level"],
        ):
            self.link.send("l")
        y += h1 + 10 * s

        h2 = 34 * s + 3 * (rh + gap) + 28 * s
        yy = self.card(bx, y, iw, h2, "PID 增益")
        for key, label in (
            ("kp", "Kp  度/mm"),
            ("ki", "Ki  度/(mm·s)"),
            ("kd", "Kd  度/(mm/s)"),
        ):
            v = self.val(key, stat)
            dl = ui.stepper(
                "pid" + key,
                (ix, yy, iiw, rh),
                label,
                f"{v:.3f}" if ok else "—",
                12.5 * s,
                HINTS[key],
                enabled=ok,
            )
            if dl and ok:
                new = round(max(0.0, v + dl * self.pid_step), 4)
                self.send_pid(stat, **{key: new})
            yy += rh + gap
        if ui.button(
            "pid_step",
            (ix, yy, half, 24 * s),
            f"步進 {self.pid_step:g}",
            12.5 * s,
            HINTS["pid_step"],
        ):
            steps = (0.001, 0.01, 0.1)
            self.pid_step = steps[(steps.index(self.pid_step) + 1) % len(steps)]
        y += h2 + 10 * s

        h2b = 34 * s + 3 * (rh + gap) + 28 * s
        yy = self.card(bx, y, iw, h2b, "濾波與積分")
        for key, label, lo, hi in (
            ("out_alpha", "輸出 α", 0.01, 1.0),
            ("d_alpha", "D α", 0.01, 1.0),
            ("int_limit", "積分上限 (度)", 0.0, 30.0),
        ):
            v = self.val(key, stat)
            dl = ui.stepper(
                "flt" + key,
                (ix, yy, iiw, rh),
                label,
                f"{v:.2f}" if ok else "—",
                12.5 * s,
                HINTS[key],
                enabled=ok,
            )
            if dl and ok:
                new = round(min(max(v + dl * self.filt_step, lo), hi), 3)
                self.send_filter(stat, **{key: new})
            yy += rh + gap
        if ui.button(
            "filt_step",
            (ix, yy, half, 24 * s),
            f"步進 {self.filt_step:g}",
            12.5 * s,
            HINTS["filt_step"],
        ):
            steps = (0.01, 0.05, 0.1, 0.5)
            self.filt_step = steps[(steps.index(self.filt_step) + 1) % len(steps)]

        # 第二欄
        bx, ix = col2, col2 + 14 * s
        y = 54 * s

        h3 = 34 * s + 3 * (rh + gap) + 28 * s
        yy = self.card(bx, y, iw, h3, "目標點與高度")
        tx, ty = self.val("tx", stat), self.val("ty", stat)
        if ui.button(
            "center",
            (bx + iw - 66 * s, y + 7 * s, 54 * s, 22 * s),
            "置中",
            11.5 * s,
            HINTS["center"],
            enabled=ok,
        ):
            self.send_target(0.0, 0.0)
        dl = ui.stepper(
            "tx",
            (ix, yy, iiw, rh),
            "目標 X (mm)",
            f"{tx:+.1f}" if ok else "—",
            12.5 * s,
            HINTS["tx"],
            enabled=ok,
        )
        if dl and ok:
            self.send_target(tx + dl * self.target_step, ty)
        yy += rh + gap
        dl = ui.stepper(
            "ty",
            (ix, yy, iiw, rh),
            "目標 Y (mm)",
            f"{ty:+.1f}" if ok else "—",
            12.5 * s,
            HINTS["ty"],
            enabled=ok,
        )
        if dl and ok:
            self.send_target(tx, ty + dl * self.target_step)
        yy += rh + gap
        hv = self.val("height", stat)
        dl = ui.stepper(
            "h",
            (ix, yy, iiw, rh),
            "平台高度 (mm)",
            f"{hv:.1f}" if ok else "—",
            12.5 * s,
            HINTS["height"],
            enabled=ok,
        )
        if dl and ok:
            lo = self.limit("h_min", stat, HEIGHT_MIN_MM)
            hi = self.limit("h_max", stat, HEIGHT_MAX_MM)
            nh = min(max(round(hv + dl * self.target_step, 1), lo), hi)
            if nh != hv:
                self.set_ov("height", nh)
                self.link.send(f"h {nh:.1f}")
        yy += rh + gap
        if ui.button(
            "target_step",
            (ix, yy, half, 24 * s),
            f"步進 {self.target_step:g} mm",
            12.5 * s,
            HINTS["target_step"],
        ):
            steps = (0.1, 0.5, 1.0, 2.0, 5.0)
            self.target_step = steps[(steps.index(self.target_step) + 1) % len(steps)]
        y += h3 + 10 * s

        h4 = 34 * s + 3 * (rh + gap) + 30 * s
        yy = self.card(bx, y, iw, h4, "伺服角度與原點")
        if ui.button(
            "origin_reset",
            (bx + iw - 66 * s, y + 7 * s, 54 * s, 22 * s),
            "還原",
            11.5 * s,
            HINTS["origin_reset"],
            enabled=ok,
        ):
            self.link.send("o r")
        cur = [self.val(f"s{i + 1}", stat) for i in range(3)]
        for i in range(3):
            dl = ui.stepper(
                f"sv{i}",
                (ix, yy, iiw, rh),
                f"腳 {i + 1}  CH{SERVO_CHANNELS[i]}",
                f"{cur[i]:.1f}°" if ok else "—",
                12.5 * s,
                HINTS["sv"],
                enabled=ok,
            )
            if dl and ok:
                new = list(cur)
                slo = self.limit("servo_min", stat, SERVO_MIN_DEG)
                shi = self.limit("servo_max", stat, SERVO_MAX_DEG)
                new[i] = round(min(max(cur[i] + dl * self.servo_step, slo), shi), 1)
                if new[i] != cur[i]:
                    for k, v in enumerate(new):
                        self.set_ov(f"s{k + 1}", v)
                    self.link.send(f"d {new[0]:.1f} {new[1]:.1f} {new[2]:.1f}")
                    self.origin_armed_until = 0.0
                    cur = new
            yy += rh + gap
        if ui.button(
            "step",
            (ix, yy, half, 24 * s),
            f"步進 {self.servo_step:g}°",
            12.5 * s,
            HINTS["step"],
        ):
            steps = (0.5, 1.0, 2.0)
            self.servo_step = steps[(steps.index(self.servo_step) + 1) % len(steps)]
        raw_mode = ok and int(stat["mode"]) == 2
        armed = time.time() < self.origin_armed_until
        if ui.button(
            "origin",
            (ix + half + 6 * s, yy, half, 24 * s),
            "再按一次確認" if armed else "寫入原點",
            12.5 * s,
            HINTS["origin"],
            enabled=raw_mode,
            active=armed,
        ):
            if armed:
                self.origin_armed_until = 0.0
                self.link.send("o")
            else:
                self.origin_armed_until = time.time() + 3.0
        y += h4 + 10 * s

        h5 = 34 * s + 3 * (rh + gap) + 28 * s
        yy = self.card(bx, y, iw, h5, "馬達延遲（v / j）")
        for i in range(3):
            key = f"bdelay{i + 1}"
            v = self.val(key, stat)
            dl = ui.stepper(
                f"delay{i}",
                (ix, yy, iiw, rh),
                f"腳 {i + 1}  延遲 (ms)",
                f"{v:.0f}" if ok and v is not None else "—",
                12.5 * s,
                HINTS["delay"],
                enabled=ok,
            )
            if dl and ok:
                new = round(
                    min(
                        max((v or 0.0) + dl * self.delay_step, 0.0), MOTOR_DELAY_MAX_MS
                    ),
                    0,
                )
                self.send_motor_delay(stat, **{key: new})
            yy += rh + gap
        if ui.button(
            "delay_step",
            (ix, yy, half, 24 * s),
            f"步進 {self.delay_step:g} ms",
            12.5 * s,
            HINTS["delay_step"],
        ):
            steps = (5.0, 10.0, 25.0, 50.0)
            self.delay_step = steps[(steps.index(self.delay_step) + 1) % len(steps)]
        y += h5 + 10 * s

        box = (bx, y, iw, 30 * s)
        if ui.inside(box):
            ui.hint = HINTS["cmd"]
        for c in ui.clicks:
            self.cmd_focus = ui.inside(box, c)
        r.rrect(bx, y, iw, 30 * s, 8 * s, ACCENT if self.cmd_focus else HAIR)
        r.rrect(bx + 1.5, y + 1.5, iw - 3, 30 * s - 3, 7 * s, BG)
        if self.cmd_text or self.cmd_focus:
            caret = "|" if self.cmd_focus and int(time.time() * 2) % 2 == 0 else ""
            r.text(self.cmd_text + caret, bx + 12 * s, y + 15 * s, 12.5 * s, TEXT, "ml")
        else:
            r.text(
                "指令  按 / 或點此輸入，Enter 送出",
                bx + 12 * s,
                y + 15 * s,
                12 * s,
                DIM,
                "ml",
            )
        y += 30 * s + 10 * s

        hh = h - y - 14 * s
        if hh > 50 * s:
            r.rrect(bx, y, iw, hh, 10 * s, CARD)
            r.text("提示", bx + 14 * s, y + 11 * s, 11.5 * s, DIM, "tl", bold=True)
            text = ui.hint or DEFAULT_HINT
            ly = y + 32 * s
            for ln in wrap_text(r, text, 12 * s, iw - 28 * s):
                if ly + 15 * s > y + hh:
                    break
                r.text(ln, bx + 14 * s, ly, 12 * s, TEXT if ui.hint else DIM, "tl")
                ly += 17 * s

    def update_camera_target(self):
        """算出目前（PID 自動平衡的固定目標，或繞圈模式隨時間移動的瞬時目
        標）的平台 mm 座標，交給 CameraWorker 畫在 annotated 預覽視窗上。跟
        center() 畫 ToF 熱圖目標十字用同一套邏輯（見那邊的註解），只是這裡
        不必換算成格點座標，直接給 mm。不受 camera_active 影響——即使目前
        是 IR 來源在驅動 PID，目標點本身跟來源無關，鏡頭預覽照樣可以疊出來
        對照。"""
        stat = self.tel.snapshot()["stat"]
        target_mm = None
        if stat and int(stat["mode"]) in (0, 5):
            tgx, tgy = stat["tx"], stat["ty"]
            if int(stat["mode"]) == 5:
                ang = (
                    0.0
                    if stat.get("orbit_settling", 0) >= 0.5
                    else math.radians(stat.get("orbit_angle", 0.0))
                )
                tgx += self.orbit_radius * math.cos(ang)
                tgy += self.orbit_radius * math.sin(ang)
            target_mm = (tgx, tgy)
        self.camera.set_target(target_mm)

    def poll_camera(self):
        """鏡頭啟用時，依 camera_rate 節流把最新偵測結果送給韌體，並更新要
        畫在預覽視窗上的目標點。送出用 send_quiet()（不是 send()）——這個頻
        率（預設 30Hz）遠高於其他指令，進訊息紀錄只會洗版，連線狀態已經有
        tel.status/tel.connected 在追蹤，不需要逐筆記錄。"""
        if self.camera is None:
            return
        self.update_camera_target()
        if not self.camera_active:
            return
        now = time.time()
        if now - self.camera_last_send < self.camera_min_interval:
            return
        self.camera_last_send = now
        st = self.camera.snapshot()
        if st.present:
            self.link.send_quiet(f"e {st.x_mm:.2f} {st.y_mm:.2f}")
        else:
            self.link.send_quiet("e none")

    def frame(self):
        self.poll_camera()
        w, h = pygame.display.get_window_size()
        self.h = h
        if not self.fullscreen:
            self.size = (w, h)
        self.s = min(max(min(w / DESIGN_W, h / DESIGN_H), 0.55), 3.0)
        s = self.s
        self.ui.s = s
        r, ui = self.r, self.ui
        r.begin(w, h)
        ui.hint = None
        d = self.tel.snapshot()
        lw, rw = 290 * s, 650 * s
        if w < lw + rw + 220:
            lw, rw = max((w - 220) * 0.3, 150), max((w - 220) * 0.7, 300)
        self.left_panel(d, 0, lw)
        self.center(d, lw + 8 * s, w - rw - 8 * s, h)
        self.right_panel(d, w - rw, rw, h)
        r.flush()

    def run(self):
        clock = pygame.time.Clock()
        count = 0
        try:
            while self.running:
                self.handle_events()
                self.frame()
                count += 1
                if self.snapshot and count >= self.frames:
                    self.save_snapshot()
                    break
                pygame.display.flip()
                clock.tick(60)
        finally:
            pygame.quit()

    def save_snapshot(self):
        w, h = pygame.display.get_window_size()
        data = self.ctx.screen.read(viewport=(0, 0, w, h), components=3)
        img = pygame.image.frombuffer(data, (w, h), "RGB")
        pygame.image.save(pygame.transform.flip(img, False, True), self.snapshot)
        print(f"已儲存畫面 {self.snapshot} ({w}x{h})")


def default_window_size():
    """依 DPI 縮放與螢幕大小決定初始視窗大小。"""
    try:
        pygame.display.init()  # 先初始化，SDL 才會套用 DPI 設定。
    except pygame.error:
        pass
    k = dpi_scale()
    w, h = int(DESIGN_W * k), int(DESIGN_H * k)
    try:
        dw, dh = pygame.display.get_desktop_sizes()[0]
        w, h = min(w, int(dw * 0.94)), min(h, int(dh * 0.88))
    except pygame.error:
        pass
    return w, h


def main():
    ap = argparse.ArgumentParser(description="平衡球平台監控介面")
    ap.add_argument("--port", help="序列埠（預設自動偵測）")
    ap.add_argument("--baud", type=int, default=BAUD_RATE)
    ap.add_argument("--demo", action="store_true", help="使用模擬資料")
    ap.add_argument("--size", help="初始視窗大小，例如 1600x900")
    ap.add_argument(
        "--gpu",
        choices=["auto", "high", "low", "default"],
        default="auto",
        help="設定 Windows 圖形偏好（high=獨顯）並重新啟動；預設不變更",
    )
    ap.add_argument("--snapshot", help="渲染後存成 PNG 並結束（除錯用）")
    ap.add_argument("--frames", type=int, default=90)
    ap.add_argument("--list-ports", action="store_true")

    ap.add_argument(
        "--camera",
        help="同時啟動鏡頭球位置追蹤的攝影機裝置（例如 /dev/video2）；"
        "顏色/位置校正需先單獨用 camera_ball --dry-run 做過一次",
    )
    ap.add_argument("--camera-width", type=int, default=1280)
    ap.add_argument("--camera-height", type=int, default=720)
    ap.add_argument("--camera-fps", type=int, default=30)
    ap.add_argument(
        "--camera-rate", type=float, default=30.0, help="送 e 指令給韌體的最高頻率 Hz"
    )
    ap.add_argument(
        "--camera-color-profile", default=None, help="預設跟 camera_ball 套件放在一起"
    )
    ap.add_argument(
        "--camera-calibration-method",
        choices=["points", "depth"],
        default=None,
        help="位置校正方式，需跟事先用 camera_ball --calibrate 做出來的校正檔"
        "一致（見 camera_ball --help 的 --calibration-method 說明）；不指定"
        "時依現有的校正檔自動判斷",
    )
    ap.add_argument(
        "--camera-calibration",
        default=None,
        help="多點校正檔路徑，預設跟 camera_ball 套件放在一起",
    )
    ap.add_argument(
        "--camera-depth-calibration",
        default=None,
        help="深度校正檔路徑，預設跟 camera_ball 套件放在一起",
    )
    ap.add_argument(
        "--camera-no-preview",
        action="store_true",
        help="不開鏡頭的三個預覽視窗（raw/mask/annotated）",
    )
    ap.add_argument("--camera-trail-seconds", type=float, default=2.0)
    ap.add_argument("--camera-hue", type=int, default=None, help="覆寫顏色設定檔的色相")
    ap.add_argument("--camera-hue-tolerance", type=int, default=None)
    ap.add_argument("--camera-sat-min", type=int, default=None)
    ap.add_argument("--camera-val-min", type=int, default=None)
    ap.add_argument(
        "--camera-keep-autofocus",
        action="store_true",
        help="不要關閉攝影機自動對焦（預設會關閉）",
    )
    ap.add_argument(
        "--camera-disable-auto-exposure",
        action="store_true",
        help="關閉攝影機自動曝光改用固定值（預設保留自動曝光，見 "
        "camera_ball/tracker.py 的說明；需搭配 --camera-exposure）",
    )
    ap.add_argument(
        "--camera-exposure", type=int, default=None, help="手動曝光值，需搭配上一個選項"
    )
    ap.add_argument(
        "--camera-keep-auto-wb",
        action="store_true",
        help="不要關閉攝影機自動白平衡（預設會關閉）",
    )
    args = ap.parse_args()

    if args.list_ports:
        for p in serial.tools.list_ports.comports():
            print(f"{p.device}\t{p.description}")
        return
    apply_gpu_option(args.gpu)
    if args.size:
        try:
            size = tuple(int(v) for v in args.size.lower().split("x"))
            assert len(size) == 2
        except (ValueError, AssertionError):
            sys.exit("--size 格式應為 寬x高，例如 1280x760")
    else:
        size = default_window_size()

    gpu_info = {"all": []}
    threading.Thread(
        target=lambda: gpu_info.update(all=detect_gpus()), daemon=True
    ).start()

    tel = Telemetry()
    link = DemoLink(tel) if args.demo else SerialLink(tel, args.port, args.baud)
    link.start()

    camera_worker = None
    if args.camera:
        # 延遲到真的要用才 import：這個套件需要 opencv，沒有 --camera 時
        # 不應該因為缺這個依賴就讓整支 heatmap.py 開不起來。
        from camera_ball import calibration as cam_calibration
        from camera_ball import color as cam_color
        from camera_ball import depth_calibration as cam_depth_calibration
        from camera_ball.worker import CameraWorker

        camera_calibration_path = (
            args.camera_calibration or cam_calibration.DEFAULT_PATH
        )
        camera_depth_calibration_path = (
            args.camera_depth_calibration or cam_depth_calibration.DEFAULT_PATH
        )
        camera_calibration_method = args.camera_calibration_method
        if camera_calibration_method is None:
            # 沒指定時依現有的校正檔自動判斷，邏輯跟 camera_ball --help 的
            # --calibration-method 一致：只有 depth 校正檔、沒有 points 校正
            # 檔才選 depth，其餘情況維持 points 這個原本的預設。
            has_points = os.path.exists(camera_calibration_path)
            has_depth = os.path.exists(camera_depth_calibration_path)
            camera_calibration_method = (
                "depth" if (has_depth and not has_points) else "points"
            )
            print(
                f">> 未指定 --camera-calibration-method，依現有校正檔自動選擇：{camera_calibration_method}"
            )

        camera_worker = CameraWorker(
            args.camera,
            args.camera_width,
            args.camera_height,
            args.camera_fps,
            color_profile_path=args.camera_color_profile or cam_color.DEFAULT_PATH,
            calibration_method=camera_calibration_method,
            calibration_path=camera_calibration_path,
            depth_calibration_path=camera_depth_calibration_path,
            show_preview=not args.camera_no_preview,
            trail_seconds=args.camera_trail_seconds,
            disable_autofocus=not args.camera_keep_autofocus,
            disable_auto_exposure=args.camera_disable_auto_exposure,
            exposure=args.camera_exposure,
            disable_auto_wb=not args.camera_keep_auto_wb,
            hue_override=args.camera_hue,
            hue_tolerance_override=args.camera_hue_tolerance,
            sat_min_override=args.camera_sat_min,
            val_min_override=args.camera_val_min,
        )
        camera_worker.start()
        if camera_worker.tracker.hue is None:
            print(
                "警告：鏡頭尚未設定顏色，請先用 "
                "python -m camera_ball --pick-color --dry-run 做一次顏色校正"
            )
        if not camera_worker.calib.calibrated:
            print(
                "警告：鏡頭尚未做位置校正，請先用 "
                f"python -m camera_ball --calibrate "
                f"--calibration-method {camera_calibration_method} "
                "--dry-run 做一次位置校正"
            )

    try:
        app = App(
            link,
            tel,
            size,
            gpu_info,
            args.snapshot,
            args.frames,
            camera_worker,
            args.camera_rate,
        )
        print(f"OpenGL: {app.gl_renderer}")
        app.run()
    except Exception:
        # pythonw 啟動時沒有主控台，崩潰原因寫入檔案方便查看。
        log = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "heatmap_crash.log"
        )
        with open(log, "w", encoding="utf-8") as f:
            f.write(traceback.format_exc())
        raise
    finally:
        link.stop()
        if camera_worker is not None:
            camera_worker.stop()


if __name__ == "__main__":
    main()
