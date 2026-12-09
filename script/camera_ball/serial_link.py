"""跟韌體（ESP32）之間的最小序列埠橋接：送 i / e 指令，順印韌體回覆。

跟 heatmap.py 的 SerialLink 功能類似但刻意不共用——heatmap.py 在模組最上層
就 import pygame/moderngl 並設定 DPI 環境變數，這個套件只需要送指令、不需要
GUI，沒必要連帶拉進那些重量級依賴。find_port() 的偵測邏輯（關鍵字 + VID:PID
+ ttyUSB/ttyACM 優先）直接比照 heatmap.py，見該檔案 find_port() 的說明。
"""

from __future__ import annotations

import threading
import time

import serial
import serial.tools.list_ports

BAUD_RATE = 115200

_KEYWORDS = ("CP210", "CH340", "UART", "SILICON LABS", "USB-SERIAL", "USB SERIAL")
_KNOWN_VID_PID = {
    (0x1A86, 0x7523),  # CH340
    (0x10C4, 0xEA60),  # CP2102/CP2104（Silicon Labs）
    (0x0403, 0x6001),  # FTDI FT232
}


def find_port() -> str | None:
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if any(k in (p.description or "").upper() for k in _KEYWORDS):
            return p.device
    for p in ports:
        if (p.vid, p.pid) in _KNOWN_VID_PID:
            return p.device
    for p in ports:
        if "ttyUSB" in p.device or "ttyACM" in p.device:
            return p.device
    return ports[0].device if ports else None


class FirmwareLink:
    """開一條序列埠送指令給韌體；背景執行緒印出韌體的文字回覆方便除錯。

    跟 heatmap.py（或其他監控程式）不能同時佔用同一個序列埠——大多數作業系統
    對序列埠是獨占存取，第二個開啟的一方會直接失敗。
    """

    def __init__(
        self, port: str | None = None, baud: int = BAUD_RATE, echo: bool = True
    ):
        self.port = port or find_port()
        if not self.port:
            raise RuntimeError("找不到序列埠，請用 --port 指定")
        self.baud = baud
        self.echo = echo
        try:
            self.ser = serial.Serial(
                self.port, self.baud, timeout=0.1, write_timeout=0.5
            )
        except serial.SerialException as e:
            raise RuntimeError(
                f"無法開啟序列埠 {self.port}（是否已被 heatmap.py 或其他程式佔用？）: {e}"
            ) from e
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()
        # 開啟序列埠通常會觸發 ESP32 重置（DTR 腳位），開機訊息跑完前送指令
        # 會被吃掉，先等一下。
        time.sleep(2.0)

    def send(self, line: str) -> None:
        self.ser.write((line + "\n").encode("utf-8"))
        self.ser.flush()

    def send_ball(self, present: bool, x: float = 0.0, y: float = 0.0) -> None:
        self.send(f"e {x:.2f} {y:.2f}" if present else "e none")

    def set_source(self, camera: bool) -> None:
        self.send("i cam" if camera else "i ir")

    def _read_loop(self) -> None:
        while self._running:
            try:
                raw = self.ser.readline()
            except serial.SerialException:
                break
            if raw and self.echo:
                text = raw.decode("utf-8", errors="ignore").rstrip()
                if text:
                    print(f"[fw] {text}")

    def close(self) -> None:
        self._running = False
        try:
            self.ser.close()
        except serial.SerialException:
            pass
