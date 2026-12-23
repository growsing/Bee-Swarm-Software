#!/usr/bin/env python3
"""LinkTrack UWB 驱动 —— Node_Frame2 帧解析，移植自 gather.py 的 uwb_loop()，协议逻辑一致。"""

import threading
import time

import serial


class UwbReader:
    """后台线程持续解析 UWB 标签坐标，get() 返回 {'x','y','z','valid'}。"""

    def __init__(self, port='/dev/ttyACM0', baud=921600):
        self.port = port
        self.baud = baud
        self._pos = {'x': None, 'y': None, 'z': None, 'valid': False}
        self._lock = threading.Lock()
        self._running = False
        self._thread = None
        self._ser = None

    def start(self):
        if self._running:
            return
        self._ser = serial.Serial(self.port, self.baud, timeout=0.05)
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass

    def get(self):
        with self._lock:
            return dict(self._pos)

    # ---- 内部 ----
    def _loop(self):
        buf = bytearray()
        while self._running:
            try:
                chunk = self._ser.read(self._ser.in_waiting or 1)
                if not chunk:
                    continue
                buf.extend(chunk)

                while len(buf) >= 4:
                    idx = buf.find(b'\x55\x04')          # 帧头 0x55 + 功能码 0x04(Node_Frame2)
                    if idx == -1:
                        buf = buf[-1:] if buf[-1] == 0x55 else bytearray()
                        break
                    if len(buf) < idx + 4:
                        buf = buf[idx:]
                        break

                    frame_len = int.from_bytes(buf[idx + 2:idx + 4], 'little')
                    if not (120 <= frame_len <= 512):
                        buf = buf[idx + 1:]
                        continue
                    if len(buf) < idx + frame_len:
                        buf = buf[idx:]
                        break

                    frame = buf[idx:idx + frame_len]
                    if (sum(frame[:-1]) & 0xFF) == frame[-1]:   # 单字节和校验
                        try:
                            def i24(b):
                                return int.from_bytes(b, 'little', signed=True)
                            pos = {
                                'x': i24(frame[13:16]) / 1000.0,
                                'y': i24(frame[16:19]) / 1000.0,
                                'z': i24(frame[19:22]) / 1000.0,
                                'valid': True,
                                'sample_at': time.monotonic(),
                            }
                            with self._lock:
                                self._pos = pos
                        except Exception:
                            pass
                    buf = buf[idx + frame_len:]
            except Exception:
                time.sleep(0.1)
