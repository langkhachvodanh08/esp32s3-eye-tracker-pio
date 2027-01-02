"""ESP32-S3 EyeMouse Mini HUD — o nho truc quan theo doi mat theo thoi gian thuc.

Hien thi 4 thanh phan gon trong 1 o nho (luon noi goc man hinh):
  1. Camera mat truc tiep (240x240) + tam theo doi mong mat
  2. 5 diem chuan (C, L, R, U, D) tu tools/directions.json
  3. Radar huong nhin (vung chet 40% + vector huong & toc do chuot muot)
  4. Thanh do thoi gian nham mat 0 -> 3.0s (Click trai / Click phai Back / Tam dung)

Phim tat:
  T     : bat / tat che do luon noi tren cung (Always on top)
  M     : bat / tat che do BLE Mouse song song voi HUD (PREVIEW,2 <-> PREVIEW,1)
  P     : tam dung / bat lai chuot BLE (tuong duong nham mat >= 3s)
  C     : hieu chuan nhanh 5 diem (SPACE lay mau -> tu luu JSON + Flash NVS ESP32-S3)
  U     : nap lai 5 diem tu directions.json vao Flash NVS ESP32-S3
  Q/Esc : thoat (tu dong tat Preview de BLE EyeMouse chay het toc do)

Usage:
    python tools/eyemouse_hud.py [COM7] [921600]
"""

from __future__ import annotations

import argparse
import io
import json
import math
import statistics
import struct
import sys
import threading
import time
import tkinter as tk
from pathlib import Path

import serial

try:
    from PIL import Image, ImageTk
except Exception:
    Image = None
    ImageTk = None

MAGIC_RAW = b"\xaa\x55\xaa\x55"
MAGIC_JPG = b"\xaa\x55\xaa\x56"
MAGIC_JPG_HM = b"\xaa\x55\xaa\x57"
HDR_LEN_RAW = 12
HDR_LEN_JPG = 16
HEATMAP_LEN = 144

CAL_PATH = Path(__file__).resolve().parent / "directions.json"

# Dong bo chinh xac voi tham so trong src/main.cpp
MOUSE_DEADZONE = 0.40
MOUSE_MIN_SPEED = 1.5
MOUSE_MAX_SPEED = 9.0
BLINK_CLICK_MIN = 0.45
BLINK_CLICK_MAX = 1.50
BLINK_PAUSE_SEC = 3.00

CAM_SIZE = 240
RADAR_SIZE = 114
BAR_W = 240
BAR_H = 58
SAMPLES_PER_POINT = 8

CAL_STEPS = [
    ("center", "Nhìn THẲNG GIỮA", "C"),
    ("left", "Liếc sang TRÁI", "L"),
    ("right", "Liếc sang PHẢI", "R"),
    ("up", "Liếc LÊN TRÊN", "U"),
    ("down", "Liếc XUỐNG DƯỚI", "D"),
]

DEFAULT_CAL = {
    "center": [124.5, 112.5],
    "left": [101.0, 110.0],
    "right": [145.0, 118.0],
    "up": [126.0, 107.0],
    "down": [124.0, 129.0],
    "coord_size": [240, 240],
}


def load_calibration(path: Path) -> dict:
    if path.exists():
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            if all(k in data for k in ("center", "left", "right", "up", "down")):
                return data
        except Exception:
            pass
    return dict(DEFAULT_CAL)


def compute_gaze_vector(x: float, y: float, cal: dict) -> tuple[float, float, float, float, str, str]:
    """Tinh (gx, gy, mag, speed, dir_label, active_key) giong het compute_mouse_velocity() trong main.cpp."""
    cx, cy = cal["center"]
    lx, ly = cal["left"]
    rx, ry = cal["right"]
    ux, uy = cal["up"]
    dx_pt, dy_pt = cal["down"]

    left_span = max(abs(cx - lx), 7.0)
    right_span = max(abs(rx - cx), 7.0)
    up_span = max(abs(cy - uy), 7.0)
    down_span = max(abs(dy_pt - cy), 7.0)

    sign_x = 1.0 if rx >= lx else -1.0
    sign_y = 1.0 if dy_pt >= uy else -1.0
    dx = (x - cx) * sign_x
    dy = (y - cy) * sign_y

    gx = dx / left_span if dx < 0.0 else dx / right_span
    gy = dy / up_span if dy < 0.0 else dy / down_span
    gx = max(min(gx, 1.6), -1.6)
    gy = max(min(gy, 1.6), -1.6)

    mag = math.hypot(gx, gy)
    if mag <= MOUSE_DEADZONE:
        return gx, gy, mag, 0.0, "GIỮA", "center"

    eff = min((mag - MOUSE_DEADZONE) / (1.0 - MOUSE_DEADZONE), 1.4)
    speed = MOUSE_MIN_SPEED + (MOUSE_MAX_SPEED - MOUSE_MIN_SPEED) * (eff * eff)

    # Xac dinh nhan huong 8 chieu (hoac 4 chieu chinh cho diem neo)
    ang = math.degrees(math.atan2(gy, gx))  # -180..180, 0=phai, -90=len, 90=xuong
    if -22.5 <= ang < 22.5:
        label = "PHẢI"
    elif 22.5 <= ang < 67.5:
        label = "XUỐNG-PHẢI"
    elif 67.5 <= ang < 112.5:
        label = "XUỐNG"
    elif 112.5 <= ang < 157.5:
        label = "XUỐNG-TRÁI"
    elif ang >= 157.5 or ang < -157.5:
        label = "TRÁI"
    elif -157.5 <= ang < -112.5:
        label = "LÊN-TRÁI"
    elif -112.5 <= ang < -67.5:
        label = "LÊN"
    else:
        label = "LÊN-PHẢI"

    if abs(gx) >= abs(gy):
        active_key = "left" if gx < 0 else "right"
    else:
        active_key = "up" if gy < 0 else "down"

    return gx, gy, mag, speed, label, active_key


class EyeMouseHUD:
    def __init__(self, port: str, baud: int, conf_min: float = 0.40, bleed_ble: bool = True):
        self.port = port
        self.baud = baud
        self.conf_min = conf_min
        self.ble_live_mode = bleed_ble  # True -> PREVIEW,2 (BLE + HUD song song), False -> PREVIEW,1
        self.topmost = True

        self.cal_data = load_calibration(CAL_PATH)
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.ser_lock = threading.Lock()
        self.ser: serial.Serial | None = None
        self.latest = None
        self.serial_err: str | None = None

        # Live tracking state
        self.eye_state = 0  # 1=T (open), 2=B (blink hold), 0=L (lost/closed)
        self.eye_xy = (120, 120)
        self.eye_conf = 0.0
        self.coord_dims = (240, 240)
        self.ble_connected: bool | None = None
        self.fw_paused: bool = False
        self.has_hud_flags: bool = False
        self.frame_times: list[float] = []
        self.fps = 0.0
        self.last_frame_mono = 0.0

        # Smooth blink timer state (updated at 33 Hz in UI loop)
        self.close_start_mono: float | None = None
        self.pause_fired_this_close = False
        self.flash_text: str | None = None
        self.flash_color = "#22c55e"
        self.flash_until = 0.0

        # Quick inline calibration state
        self.cal_active = False
        self.cal_capturing = False
        self.cal_step_idx = 0
        self.cal_xs: list[int] = []
        self.cal_ys: list[int] = []
        self.cal_temp: dict = {}

        # Build compact sleek window
        self.root = tk.Tk()
        self.root.title("EyeMouse HUD")
        self.root.configure(bg="#0b0f19")
        self.root.resizable(False, False)
        self.root.attributes("-topmost", self.topmost)
        # Dat mac dinh o goc tren-phai man hinh cho gon
        sw = self.root.winfo_screenwidth()
        self.root.geometry(f"+{max(20, sw - 292)}+36")

        # 1) Header status bar
        self.hdr_frame = tk.Frame(self.root, bg="#131a2a", padx=8, pady=5)
        self.hdr_frame.pack(fill="x")
        self.hdr_dot = tk.Label(self.hdr_frame, text="●", fg="#f59e0b", bg="#131a2a", font=("Segoe UI", 10, "bold"))
        self.hdr_dot.pack(side="left")
        self.hdr_var = tk.StringVar(value=f"Kết nối {port}...")
        tk.Label(
            self.hdr_frame, textvariable=self.hdr_var, fg="#e2e8f0", bg="#131a2a", font=("Consolas", 9, "bold"), anchor="w"
        ).pack(side="left", padx=(3, 0))

        self.pin_btn = tk.Label(
            self.hdr_frame, text="GHIM", fg="#38bdf8", bg="#1e293b", font=("Consolas", 8, "bold"), padx=5, pady=1, cursor="hand2"
        )
        self.pin_btn.pack(side="right")
        self.pin_btn.bind("<Button-1>", lambda _e: self.toggle_topmost())

        # Optional 1-line calibration banner (chi hien khi bam C / thong bao NVS)
        self.banner_var = tk.StringVar(value="")
        self.banner_lbl = tk.Label(
            self.root,
            textvariable=self.banner_var,
            fg="#fde68a",
            bg="#1e293b",
            font=("Consolas", 8, "bold"),
            padx=6,
            pady=3,
            anchor="w",
            wraplength=248,
            justify="left",
        )
        self.banner_visible = False

        # 2) Live Eye Camera Canvas (240x240 + 5 anchor points)
        cam_wrap = tk.Frame(self.root, bg="#0b0f19", padx=8, pady=(6, 4))
        cam_wrap.pack()
        self.cam_canvas = tk.Canvas(
            cam_wrap,
            width=CAM_SIZE,
            height=CAM_SIZE,
            bg="#000000",
            highlightthickness=1,
            highlightbackground="#334155",
        )
        self.cam_canvas.pack()
        self.cam_photo = None
        self.cam_img_item = None

        # 3) Gaze Radar + Direction Readout
        mid = tk.Frame(self.root, bg="#111827", padx=8, pady=6)
        mid.pack(fill="x", padx=8, pady=(2, 4))

        self.radar_canvas = tk.Canvas(
            mid, width=RADAR_SIZE, height=RADAR_SIZE, bg="#0b0f19", highlightthickness=0
        )
        self.radar_canvas.pack(side="left")

        info = tk.Frame(mid, bg="#111827", padx=8)
        info.pack(side="left", fill="both", expand=True)

        tk.Label(info, text="HƯỚNG NHÌN", fg="#64748b", bg="#111827", font=("Consolas", 8, "bold"), anchor="w").pack(
            fill="x"
        )
        self.dir_var = tk.StringVar(value="GIỮA")
        self.dir_lbl = tk.Label(
            info, textvariable=self.dir_var, fg="#22c55e", bg="#111827", font=("Consolas", 13, "bold"), anchor="w"
        )
        self.dir_lbl.pack(fill="x", pady=(1, 4))

        self.spd_var = tk.StringVar(value="Tốc độ: 0.0")
        tk.Label(info, textvariable=self.spd_var, fg="#cbd5e1", bg="#111827", font=("Consolas", 9), anchor="w").pack(
            fill="x"
        )
        self.eye_var = tk.StringVar(value="Mắt: Đang tìm...")
        self.eye_lbl = tk.Label(
            info, textvariable=self.eye_var, fg="#94a3b8", bg="#111827", font=("Consolas", 9), anchor="w"
        )
        self.eye_lbl.pack(fill="x", pady=(2, 6))

        self.mode_btn = tk.Label(
            info,
            text="BLE: ĐANG BẬT",
            fg="#bbf7d0",
            bg="#14532d",
            font=("Consolas", 8, "bold"),
            padx=5,
            pady=2,
            cursor="hand2",
        )
        self.mode_btn.pack(anchor="w")
        self.mode_btn.bind("<Button-1>", lambda _e: self.toggle_ble_mode())

        # 4) Blink Duration Bar (0 -> 3.0s)
        bot = tk.Frame(self.root, bg="#0b0f19", padx=8, pady=(2, 6))
        bot.pack(fill="x")
        self.blink_canvas = tk.Canvas(
            bot, width=BAR_W, height=BAR_H, bg="#111827", highlightthickness=1, highlightbackground="#1e293b"
        )
        self.blink_canvas.pack()

        # Tiny footer shortcut hint
        tk.Label(
            self.root,
            text="C: căn 5 điểm | U: nạp NVS | M: BLE | P: dừng | Q: thoát",
            fg="#64748b",
            bg="#0b0f19",
            font=("Consolas", 7),
            pady=2,
        ).pack()

        # Hotkeys
        self.root.bind("<t>", lambda _e: self.toggle_topmost())
        self.root.bind("<T>", lambda _e: self.toggle_topmost())
        self.root.bind("<m>", lambda _e: self.toggle_ble_mode())
        self.root.bind("<M>", lambda _e: self.toggle_ble_mode())
        self.root.bind("<p>", lambda _e: self._send_cmd("PAUSE,T"))
        self.root.bind("<P>", lambda _e: self._send_cmd("PAUSE,T"))
        self.root.bind("<c>", self.start_calibration)
        self.root.bind("<C>", self.start_calibration)
        self.root.bind("<space>", self.trigger_cal_capture)
        self.root.bind("<u>", self.push_cal_nvs)
        self.root.bind("<U>", self.push_cal_nvs)
        self.root.bind("<q>", lambda _e: self.close())
        self.root.bind("<Q>", lambda _e: self.close())
        self.root.bind("<Escape>", self.on_escape)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

        self._draw_radar(0.0, 0.0, 0.0, False, False)
        self._draw_blink_bar(0.0, False)

        self.thread = threading.Thread(target=self.reader_loop, daemon=True)
        self.thread.start()
        self.root.after(30, self.tick)

    def _show_banner(self, text: str, fg: str = "#fde68a", bg: str = "#1e293b", auto_hide_ms: int = 0):
        self.banner_var.set(text)
        self.banner_lbl.config(fg=fg, bg=bg)
        if not self.banner_visible:
            self.banner_lbl.pack(fill="x", after=self.hdr_frame)
            self.banner_visible = True
        if auto_hide_ms > 0:
            self.root.after(auto_hide_ms, self._maybe_hide_banner)

    def _maybe_hide_banner(self):
        if not self.cal_active and self.banner_visible:
            self.banner_lbl.pack_forget()
            self.banner_visible = False

    def _send_cmd(self, cmd: str) -> bool:
        with self.ser_lock:
            if self.ser is None or not self.ser.is_open:
                return False
            try:
                self.ser.write((cmd.rstrip("\r\n") + "\n").encode("ascii"))
                self.ser.flush()
                return True
            except Exception:
                return False

    def toggle_topmost(self):
        self.topmost = not self.topmost
        self.root.attributes("-topmost", self.topmost)
        self.pin_btn.config(
            fg="#38bdf8" if self.topmost else "#64748b",
            bg="#1e293b" if self.topmost else "#0f172a",
        )

    def toggle_ble_mode(self):
        self.ble_live_mode = not self.ble_live_mode
        if self.ble_live_mode:
            self._send_cmd("PREVIEW,2")
            self.mode_btn.config(text="BLE: ĐANG BẬT", fg="#bbf7d0", bg="#14532d")
        else:
            self._send_cmd("PREVIEW,1")
            self.mode_btn.config(text="BLE: TẠM TẮT", fg="#fde68a", bg="#451a03")

    def _sync_cal_to_esp(self, cal: dict) -> bool:
        try:
            cx, cy = cal["center"]
            lx, ly = cal["left"]
            rx, ry = cal["right"]
            ux, uy = cal["up"]
            dx, dy = cal["down"]
        except Exception:
            return False
        cmd = f"CAL,{cx:.1f},{cy:.1f},{lx:.1f},{ly:.1f},{rx:.1f},{ry:.1f},{ux:.1f},{uy:.1f},{dx:.1f},{dy:.1f}"
        return self._send_cmd(cmd)

    def push_cal_nvs(self, _event=None):
        ok = self._sync_cal_to_esp(self.cal_data)
        if ok:
            self._show_banner("✓ Đã nạp 5 điểm vào Flash NVS ESP32-S3!", "#bbf7d0", "#14532d", 2400)
        else:
            self._show_banner("Chưa kết nối cổng COM để nạp NVS.", "#fecaca", "#7f1d1d", 2200)

    def start_calibration(self, _event=None):
        self.cal_active = True
        self.cal_capturing = False
        self.cal_step_idx = 0
        self.cal_temp = {}
        self.cal_xs = []
        self.cal_ys = []
        self._send_cmd("PREVIEW,1")  # Tam dung chuot BLE luc dang hieu chuan
        self._update_cal_banner()

    def _update_cal_banner(self):
        if not self.cal_active:
            return
        name, text, _ = CAL_STEPS[self.cal_step_idx]
        n = self.cal_step_idx + 1
        if self.cal_capturing:
            self._show_banner(f"[{n}/5 {name.upper()}] Lấy mẫu {len(self.cal_xs)}/{SAMPLES_PER_POINT}...", "#fef08a", "#334155")
        else:
            self._show_banner(f"[{n}/5] {text} -> bấm SPACE", "#fde68a", "#1e3a5f")

    def trigger_cal_capture(self, _event=None):
        if not self.cal_active or self.cal_capturing:
            return
        self.cal_capturing = True
        self.cal_xs = []
        self.cal_ys = []
        self._update_cal_banner()

    def _finish_calibration(self):
        result = dict(self.cal_temp)
        result["coord_size"] = [self.coord_dims[0], self.coord_dims[1]]
        result["on_ratio"] = 0.42
        result["off_ratio"] = 0.25
        result["meta"] = {
            "conf_min": self.conf_min,
            "samples_per_point": SAMPLES_PER_POINT,
            "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        CAL_PATH.write_text(json.dumps(result, indent=2), encoding="utf-8")
        self.cal_data = result
        self.cal_active = False
        self.cal_capturing = False
        synced = self._sync_cal_to_esp(result)
        if self.ble_live_mode:
            self._send_cmd("PREVIEW,2")
        msg = "✓ Đã lưu 5 điểm + nạp NVS ESP32!" if synced else "✓ Đã lưu directions.json!"
        self._show_banner(msg, "#bbf7d0", "#14532d", 2600)

    def on_escape(self, _event=None):
        if self.cal_active:
            self.cal_active = False
            self.cal_capturing = False
            if self.ble_live_mode:
                self._send_cmd("PREVIEW,2")
            self._maybe_hide_banner()
        else:
            self.close()

    def reader_loop(self):
        try:
            ser = serial.Serial()
            ser.port = self.port
            ser.baudrate = self.baud
            ser.timeout = 0.05
            ser.dtr = False
            ser.rts = False
            ser.open()
        except Exception as e:
            self.serial_err = f"Lỗi {self.port}: {e}"
            return

        rx = bytearray()
        with self.ser_lock:
            self.ser = ser

        try:
            ser.reset_input_buffer()
            initial_cmd = "PREVIEW,2" if self.ble_live_mode else "PREVIEW,1"
            self._send_cmd(initial_cmd)
            last_rx = time.monotonic()
            last_req = last_rx
            req_count = 0
            got_frame = False
            kicked = False

            while not self.stop_event.is_set():
                chunk = ser.read(max(ser.in_waiting, 512))
                now_m = time.monotonic()
                if chunk:
                    rx.extend(chunk)
                    last_rx = now_m
                elif not kicked and now_m - last_rx > 1.8:
                    kicked = True
                    ser.rts = True
                    time.sleep(0.08)
                    ser.rts = False
                    time.sleep(0.6)
                    self._send_cmd("PREVIEW,2" if self.ble_live_mode else "PREVIEW,1")
                    last_rx = time.monotonic()
                    last_req = last_rx

                if not got_frame and now_m - last_req > 0.7:
                    req_count += 1
                    # Tu dong lui ve PREVIEW,1 neu firmware chua cap nhat PREVIEW,2
                    cmd = "PREVIEW,1" if (req_count >= 2 and not self.has_hud_flags) else (
                        "PREVIEW,2" if self.ble_live_mode else "PREVIEW,1"
                    )
                    self._send_cmd(cmd)
                    last_req = now_m

                newest = None
                while True:
                    cands = []
                    for mb, mk in ((MAGIC_RAW, "raw"), (MAGIC_JPG, "jpg"), (MAGIC_JPG_HM, "jpg_hm")):
                        pos = rx.find(mb)
                        if pos >= 0:
                            cands.append((pos, mk))
                    if not cands:
                        if len(rx) > 3:
                            del rx[:-3]
                        break
                    idx, kind = min(cands, key=lambda kv: kv[0])
                    if idx > 0:
                        del rx[:idx]

                    if kind in ("jpg", "jpg_hm"):
                        hm_len = HEATMAP_LEN if kind == "jpg_hm" else 0
                        if len(rx) < 4 + HDR_LEN_JPG:
                            break
                        hdr = bytes(rx[4 : 4 + HDR_LEN_JPG])
                        x, y, c100, st, dir_byte, w, h, jlen = struct.unpack("<hhHBBHHI", hdr)
                        if w == 0 or h == 0 or w > 640 or h > 640 or jlen == 0 or jlen > 150000:
                            del rx[:4]
                            continue
                        total = 4 + HDR_LEN_JPG + hm_len + jlen
                        if len(rx) < total:
                            break
                        hm_bytes = bytes(rx[4 + HDR_LEN_JPG : 4 + HDR_LEN_JPG + hm_len]) if hm_len else None
                        payload = bytes(rx[4 + HDR_LEN_JPG + hm_len : total])
                        del rx[:total]
                        newest = (x, y, c100 / 100.0, st, dir_byte, w, h, payload, True, hm_bytes)
                    else:
                        if len(rx) < 4 + HDR_LEN_RAW:
                            break
                        hdr = bytes(rx[4 : 4 + HDR_LEN_RAW])
                        x, y, c100, st, dir_byte, w, h = struct.unpack("<hhHBBHH", hdr)
                        if w == 0 or h == 0 or w > 320 or h > 320:
                            del rx[:4]
                            continue
                        total = 4 + HDR_LEN_RAW + w * h
                        if len(rx) < total:
                            break
                        payload = bytes(rx[4 + HDR_LEN_RAW : total])
                        del rx[:total]
                        newest = (x, y, c100 / 100.0, st, dir_byte, w, h, payload, False, None)

                if newest is not None:
                    got_frame = True
                    with self.lock:
                        self.latest = newest
        finally:
            self._send_cmd("PREVIEW,0")
            time.sleep(0.05)
            with self.ser_lock:
                self.ser = None
                try:
                    ser.close()
                except Exception:
                    pass

    def _draw_camera(self, x: int, y: int, conf: float, st: int, w: int, h: int, payload: bytes, is_jpg: bool,
                     hm_bytes: bytes | None, active_key: str | None):
        if Image is not None and ImageTk is not None:
            try:
                img = Image.open(io.BytesIO(payload)) if is_jpg else Image.frombytes("L", (w, h), payload)
                if img.size != (CAM_SIZE, CAM_SIZE):
                    img = img.resize((CAM_SIZE, CAM_SIZE), Image.Resampling.BILINEAR)
                self.cam_photo = ImageTk.PhotoImage(img)
                if self.cam_img_item is None:
                    self.cam_img_item = self.cam_canvas.create_image(0, 0, image=self.cam_photo, anchor="nw")
                else:
                    self.cam_canvas.itemconfig(self.cam_img_item, image=self.cam_photo)
            except Exception:
                return

        self.cam_canvas.delete("ov")
        coord_w = float(w) if is_jpg else 96.0
        coord_h = float(h) if is_jpg else 96.0
        mx = CAM_SIZE / coord_w
        my = CAM_SIZE / coord_h

        # Heatmap diem nong FOMO nhe (chi to o >= 15% de anh mat luon sac net)
        if hm_bytes:
            step_x = CAM_SIZE / 12.0
            step_y = CAM_SIZE / 12.0
            for gy in range(12):
                py_g = (gy + 0.5) * step_y
                for gx in range(12):
                    prob = hm_bytes[gy * 12 + gx] / 255.0
                    if prob >= 0.40:
                        r_d, col_d = 3, "#ff1744"
                    elif prob >= 0.18:
                        r_d, col_d = 2, "#ff9100"
                    else:
                        continue
                    px_g = (gx + 0.5) * step_x
                    self.cam_canvas.create_oval(
                        px_g - r_d, py_g - r_d, px_g + r_d, py_g + r_d, fill=col_d, outline="", tags="ov"
                    )

        # 5 diem chuan (C, L, R, U, D)
        pts = self.cal_temp if self.cal_active else self.cal_data
        cal_scale_ok = True
        if not self.cal_active:
            cs = self.cal_data.get("coord_size", [240, 240])
            if abs(cs[0] - coord_w) > 25:
                cal_scale_ok = False

        if cal_scale_ok:
            for key, _, badge in CAL_STEPS:
                if key not in pts:
                    continue
                px_c, py_c = pts[key][0] * mx, pts[key][1] * my
                if self.cal_active:
                    col, lw = "#fde047", 2
                elif key == active_key and st == 1:
                    col, lw = "#22c55e", 2
                else:
                    col, lw = "#38bdf8", 1
                self.cam_canvas.create_oval(
                    px_c - 5, py_c - 5, px_c + 5, py_c + 5, outline=col, width=lw, tags="ov"
                )
                self.cam_canvas.create_text(
                    px_c + 10, py_c - 8, text=badge, fill=col, font=("Consolas", 8, "bold"), tags="ov"
                )
                if not self.cal_active and key == active_key and st == 1:
                    self.cam_canvas.create_line(
                        x * mx, y * my, px_c, py_c, fill="#22c55e", width=1, dash=(2, 2), tags="ov"
                    )

        # Dau cong bam mong mat
        if st == 1:
            px, py = x * mx, y * my
            self.cam_canvas.create_oval(px - 7, py - 7, px + 7, py + 7, outline="#f97316", width=2, tags="ov")
            self.cam_canvas.create_line(px - 11, py, px + 11, py, fill="#facc15", width=2, tags="ov")
            self.cam_canvas.create_line(px, py - 11, px, py + 11, fill="#facc15", width=2, tags="ov")
            self.cam_canvas.create_text(
                min(CAM_SIZE - 22, px + 18),
                max(10, py - 12),
                text=f"{int(conf * 100)}%",
                fill="#facc15",
                font=("Consolas", 9, "bold"),
                tags="ov",
            )
        elif st == 2:
            px, py = x * mx, y * my
            self.cam_canvas.create_oval(px - 8, py - 8, px + 8, py + 8, outline="#38bdf8", width=2, tags="ov")
            self.cam_canvas.create_text(
                min(CAM_SIZE - 24, px + 20),
                max(10, py - 12),
                text="NHẮM",
                fill="#38bdf8",
                font=("Consolas", 8, "bold"),
                tags="ov",
            )

    def _draw_radar(self, gx: float, gy: float, mag: float, eye_open: bool, paused: bool):
        c = self.radar_canvas
        c.delete("all")
        cx = cy = RADAR_SIZE // 2
        r_outer = RADAR_SIZE // 2 - 11  # 46 px = bien 1.25
        scale = r_outer / 1.25
        r_cal = 1.0 * scale
        r_dz = MOUSE_DEADZONE * scale

        # Nen radar + vong tron tham chieu 1.0 + vung chet 40%
        c.create_oval(cx - r_outer, cy - r_outer, cx + r_outer, cy + r_outer, fill="#0f172a", outline="#334155", width=1)
        c.create_oval(cx - r_cal, cy - r_cal, cx + r_cal, cy + r_cal, outline="#1e293b", width=1, dash=(2, 2))
        c.create_oval(cx - r_dz, cy - r_dz, cx + r_dz, cy + r_dz, fill="#052e16", outline="#15803d", width=1)

        # Truc X/Y + nhan U D L R
        c.create_line(cx - r_outer, cy, cx + r_outer, cy, fill="#1e293b", width=1)
        c.create_line(cx, cy - r_outer, cx, cy + r_outer, fill="#1e293b", width=1)
        c.create_text(cx, 6, text="U", fill="#64748b", font=("Consolas", 7, "bold"))
        c.create_text(cx, RADAR_SIZE - 6, text="D", fill="#64748b", font=("Consolas", 7, "bold"))
        c.create_text(6, cy, text="L", fill="#64748b", font=("Consolas", 7, "bold"))
        c.create_text(RADAR_SIZE - 6, cy, text="R", fill="#64748b", font=("Consolas", 7, "bold"))

        if paused:
            c.create_oval(cx - 7, cy - 7, cx + 7, cy + 7, fill="#7f1d1d", outline="#ef4444", width=2)
            c.create_text(cx, cy, text="||", fill="#fecaca", font=("Consolas", 7, "bold"))
            return

        if not eye_open:
            # Con tro dong bang o tam khi dang nham mat
            c.create_oval(cx - 6, cy - 6, cx + 6, cy + 6, fill="#0c4a6e", outline="#38bdf8", width=2)
            return

        # Vector huong nhin (gioi han trong vong radar)
        clamped_mag = min(mag, 1.25)
        if mag > 1e-4:
            vx_n = (gx / mag) * clamped_mag
            vy_n = (gy / mag) * clamped_mag
        else:
            vx_n = vy_n = 0.0
        px = cx + vx_n * scale
        py = cy + vy_n * scale

        if mag <= MOUSE_DEADZONE:
            dot_col = "#22c55e"
        elif mag < 0.85:
            dot_col = "#facc15"
        else:
            dot_col = "#f97316"
            c.create_line(cx, cy, px, py, fill="#f97316", width=2, arrow=tk.LAST, arrowshape=(7, 9, 3))

        if MOUSE_DEADZONE < mag < 0.85:
            c.create_line(cx, cy, px, py, fill="#facc15", width=2, arrow=tk.LAST, arrowshape=(7, 9, 3))

        c.create_oval(px - 5, py - 5, px + 5, py + 5, fill=dot_col, outline="#ffffff", width=1)

    def _draw_blink_bar(self, dur_sec: float, is_closing: bool):
        c = self.blink_canvas
        c.delete("all")
        now_m = time.monotonic()

        pad = 8
        bx0, by0 = pad, 21
        bx1, by1 = BAR_W - pad, 39
        bw = bx1 - bx0

        # Tieu de phia tren thanh do
        if now_m < self.flash_until and self.flash_text:
            title = self.flash_text
            title_col = self.flash_color
            right_txt = ""
        elif is_closing:
            if dur_sec < BLINK_CLICK_MIN:
                title, title_col = "Chớp tự nhiên...", "#94a3b8"
            elif dur_sec < BLINK_CLICK_MAX:
                title, title_col = "Mở mắt -> CLICK TRÁI", "#4ade80"
            elif dur_sec < BLINK_PAUSE_SEC:
                title, title_col = "Mở mắt -> BACK (PHẢI)", "#fbbf24"
            else:
                title, title_col = "ĐÃ ĐỔI TẠM DỪNG!", "#f87171"
            right_txt = f"{dur_sec:.2f}s"
        else:
            title = "Thanh đo nhắm mắt"
            title_col = "#94a3b8"
            right_txt = "0.00s"

        c.create_text(bx0, 10, text=title, fill=title_col, font=("Consolas", 8, "bold"), anchor="w")
        if right_txt:
            c.create_text(bx1, 10, text=right_txt, fill="#e2e8f0", font=("Consolas", 8, "bold"), anchor="e")

        # Nen vung mau nhe cho 3 nguong
        x_click = bx0 + bw * (BLINK_CLICK_MIN / BLINK_PAUSE_SEC)
        x_back = bx0 + bw * (BLINK_CLICK_MAX / BLINK_PAUSE_SEC)

        c.create_rectangle(bx0, by0, x_click, by1, fill="#1e293b", outline="")
        c.create_rectangle(x_click, by0, x_back, by1, fill="#052e16", outline="")
        c.create_rectangle(x_back, by0, bx1, by1, fill="#451a03", outline="")

        # Phan da dien theo thoi gian nham mat
        ratio = min(max(dur_sec / BLINK_PAUSE_SEC, 0.0), 1.0)
        if ratio > 0.0:
            if dur_sec < BLINK_CLICK_MIN:
                fill_col = "#64748b"
            elif dur_sec < BLINK_CLICK_MAX:
                fill_col = "#22c55e"
            elif dur_sec < BLINK_PAUSE_SEC:
                fill_col = "#f59e0b"
            else:
                fill_col = "#ef4444"
            c.create_rectangle(bx0, by0, bx0 + bw * ratio, by1, fill=fill_col, outline="")

        # Vien thanh + vach moc 0.45s, 1.5s, 3.0s
        c.create_rectangle(bx0, by0, bx1, by1, outline="#475569", width=1)
        c.create_line(x_click, by0, x_click, by1, fill="#cbd5e1", width=1)
        c.create_line(x_back, by0, x_back, by1, fill="#cbd5e1", width=1)

        # Nhan moc duoi thanh
        c.create_text(x_click, 49, text="0.45s Trái", fill="#4ade80", font=("Consolas", 7), anchor="w")
        c.create_text(x_back + 2, 49, text="1.5s Back", fill="#fbbf24", font=("Consolas", 7), anchor="w")
        c.create_text(bx1, 49, text="3s", fill="#f87171", font=("Consolas", 7, "bold"), anchor="e")

    def tick(self):
        now_m = time.monotonic()

        if self.serial_err:
            self.hdr_dot.config(fg="#ef4444")
            self.hdr_var.set(self.serial_err[:28])
            self.root.after(200, self.tick)
            return

        item = None
        with self.lock:
            if self.latest is not None:
                item = self.latest
                self.latest = None

        if item is not None:
            x, y, conf, st, dir_byte, w, h, payload, is_jpg, hm_bytes = item
            self.eye_xy = (x, y)
            self.eye_conf = conf
            self.eye_state = st
            self.coord_dims = (w, h)
            self.last_frame_mono = now_m

            if dir_byte & 0x40:
                self.has_hud_flags = True
                self.ble_connected = bool(dir_byte & 0x10)
                self.fw_paused = bool(dir_byte & 0x20)

            now_t = time.time()
            self.frame_times.append(now_t)
            self.frame_times = [t for t in self.frame_times if now_t - t <= 3.0]
            if len(self.frame_times) >= 2 and self.frame_times[-1] > self.frame_times[0]:
                self.fps = (len(self.frame_times) - 1) / (self.frame_times[-1] - self.frame_times[0])

            # Lay mau hieu chuan nhanh neu dang bat che do C
            if self.cal_active and self.cal_capturing and st == 1 and conf >= self.conf_min:
                self.cal_xs.append(x)
                self.cal_ys.append(y)
                if len(self.cal_xs) >= SAMPLES_PER_POINT:
                    key, _, _ = CAL_STEPS[self.cal_step_idx]
                    self.cal_temp[key] = [
                        round(statistics.median(self.cal_xs), 1),
                        round(statistics.median(self.cal_ys), 1),
                    ]
                    self.cal_capturing = False
                    self.cal_step_idx += 1
                    if self.cal_step_idx >= len(CAL_STEPS):
                        self._finish_calibration()
                    else:
                        self._update_cal_banner()
                else:
                    self._update_cal_banner()

            # Tinh vector huong nhin + ve camera + radar
            if st == 1:
                gx, gy, mag, spd, label, active_key = compute_gaze_vector(x, y, self.cal_data)
            else:
                gx, gy, mag, spd, label, active_key = 0.0, 0.0, 0.0, 0.0, "KHÓA TÂM", None

            self._draw_camera(x, y, conf, st, w, h, payload, is_jpg, hm_bytes, active_key)
            self._draw_radar(gx, gy, mag, st == 1, self.fw_paused)

            if self.fw_paused:
                self.dir_var.set("TẠM DỪNG")
                self.dir_lbl.config(fg="#f87171")
                self.spd_var.set("Chuột đã khóa")
            elif st == 1:
                self.dir_var.set(label)
                self.dir_lbl.config(fg="#22c55e" if label == "GIỮA" else "#facc15")
                self.spd_var.set(f"Tốc độ: {spd:.1f} px")
            else:
                self.dir_var.set("KHÓA TÂM")
                self.dir_lbl.config(fg="#38bdf8")
                self.spd_var.set("Tốc độ: 0.0 px")

            if st == 1:
                self.eye_var.set(f"Mở mắt ({int(conf * 100)}%)")
                self.eye_lbl.config(fg="#86efac")
            elif st == 2:
                self.eye_var.set("Đang nhắm mắt...")
                self.eye_lbl.config(fg="#38bdf8")
            else:
                self.eye_var.set("Nhắm / Khuất mắt")
                self.eye_lbl.config(fg="#fbbf24")

            # Cap nhat header BLE + FPS
            if self.has_hud_flags:
                if self.fw_paused:
                    self.hdr_dot.config(fg="#ef4444")
                    self.hdr_var.set(f"TẠM DỪNG | {self.fps:.1f} FPS")
                elif self.ble_connected:
                    self.hdr_dot.config(fg="#22c55e")
                    self.hdr_var.set(f"BLE OK | {self.fps:.1f} FPS")
                else:
                    self.hdr_dot.config(fg="#f59e0b")
                    self.hdr_var.set(f"Chờ BLE | {self.fps:.1f} FPS")
            else:
                self.hdr_dot.config(fg="#38bdf8")
                self.hdr_var.set(f"LIVE | {self.fps:.1f} FPS")

        # Cap nhat thanh do thoi gian nham mat muot 33 Hz
        if self.last_frame_mono > 0.0:
            is_closed = self.eye_state != 1
            if is_closed:
                if self.close_start_mono is None:
                    self.close_start_mono = now_m
                    self.pause_fired_this_close = False
                dur = now_m - self.close_start_mono
                if not self.pause_fired_this_close and dur >= BLINK_PAUSE_SEC and not self.cal_active:
                    self.pause_fired_this_close = True
                    self.flash_text = "⏸ ĐÃ ĐỔI TẠM DỪNG / BẬT LẠI"
                    self.flash_color = "#f87171"
                    self.flash_until = now_m + 1.4
                self._draw_blink_bar(dur, True)
            else:
                if self.close_start_mono is not None:
                    dur = now_m - self.close_start_mono
                    self.close_start_mono = None
                    if not self.pause_fired_this_close and not self.cal_active and not self.fw_paused:
                        if BLINK_CLICK_MIN <= dur < BLINK_CLICK_MAX:
                            self.flash_text = f"✓ CLICK TRÁI ({dur:.2f}s)"
                            self.flash_color = "#4ade80"
                            self.flash_until = now_m + 1.3
                        elif BLINK_CLICK_MAX <= dur < BLINK_PAUSE_SEC:
                            self.flash_text = f"✓ CLICK PHẢI / BACK ({dur:.2f}s)"
                            self.flash_color = "#fbbf24"
                            self.flash_until = now_m + 1.3
                self._draw_blink_bar(0.0, False)

        self.root.after(30, self.tick)

    def close(self):
        self.stop_event.set()
        self._send_cmd("PREVIEW,0")
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def parse_args(argv: list[str]) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="ESP32-S3 EyeMouse Mini HUD")
    p.add_argument("port", nargs="?", default="COM7", help="Cong COM (mac dinh: COM7)")
    p.add_argument("baud", nargs="?", type=int, default=921600, help="Toc do baud (mac dinh: 921600)")
    p.add_argument("--conf", type=float, default=0.40, help="Nguong confidence toi thieu")
    p.add_argument("--preview-only", action="store_true", help="Chi xem HUD, tam tat chuot BLE (PREVIEW,1)")
    return p.parse_args(argv)


if __name__ == "__main__":
    args = parse_args(sys.argv[1:])
    EyeMouseHUD(args.port, args.baud, conf_min=args.conf, bleed_ble=not args.preview_only).run()
