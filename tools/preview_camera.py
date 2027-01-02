"""
Low-latency live 96x96 grayscale camera preview + FOMO iris detection overlay
+ interactive 5-point calibration saved to tools/directions.json.

Usage:
    python tools/preview_camera.py [COM7] [921600] [--conf 0.50]

Controls:
    C       : bat dau / chay lai hieu chuan 5 diem (luu directions.json + nap NVS ESP32-S3)
    U       : nap 5 diem trong directions.json hien tai vao Flash NVS cua ESP32-S3
    SPACE   : lay 8 mau cho huong hien tai (khi dang o che do hieu chuan)
    R       : lay lai huong truoc do (khi dang hieu chuan)
    S       : luu anh hien tai ra snapshot.jpg
    Q       : thoat (tu dong tat Preview, quay lai BLE EyeMouse)
    Esc     : huy che do hieu chuan (hoac thoat neu khong hieu chuan)
"""

import argparse
import io
import json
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
DIR_NAMES = {0: "CENTER", 1: "UP", 2: "DOWN", 3: "LEFT", 4: "RIGHT"}
DISPLAY_SIZE = 480  # Hien thi muot 480x480 px
SCALE = 5
CAL_PATH = Path(__file__).resolve().parent / "directions.json"
SAMPLES_PER_POINT = 8
ON_RATIO = 0.42
OFF_RATIO = 0.25

CAL_STEPS = [
    ("center", "Nhin THANG VAO GIUA", "C"),
    ("left", "Nhin sang TRAI", "L"),
    ("right", "Nhin sang PHAI", "R"),
    ("up", "Nhin LEN TREN", "U"),
    ("down", "Nhin XUONG DUOI", "D"),
]


class PreviewApp:
    def __init__(self, port: str, baud: int, conf_min: float = 0.50):
        self.port = port
        self.baud = baud
        self.conf_min = conf_min
        self.stop_event = threading.Event()
        self.latest = None
        self.lock = threading.Lock()
        self.ser_lock = threading.Lock()
        self.ser = None
        self.last_raw = None
        self.last_dims = (96, 96)
        self.frame_times = []
        self.error_msg = None

        # Calibration state
        self.cal_data = self._load_calibration()
        self.cal_active = False
        self.cal_step_idx = 0
        self.cal_capturing = False
        self.cal_xs = []
        self.cal_ys = []
        self.cal_temp = {}
        self.cal_cur_dir = 0

        self.root = tk.Tk()
        self.root.title(f"ESP32-S3 OV3660 Preview & Calibrate ({port} @ {baud})")
        self.root.configure(bg="#111111")

        self.status_var = tk.StringVar(value=f"Dang ket noi {port} @ {baud}...")
        tk.Label(
            self.root,
            textvariable=self.status_var,
            fg="#e0e0e0",
            bg="#1e1e1e",
            font=("Consolas", 11),
            padx=8,
            pady=6,
            anchor="w",
        ).pack(fill="x")

        self.cal_var = tk.StringVar(
            value="Bam C de hieu chuan 5 diem (vua nhin anh vua lay mau)"
            if not self.cal_data
            else f"Da nap directions.json  |  Bam C de hieu chuan lai  (conf>={conf_min:.2f})"
        )
        self.cal_label = tk.Label(
            self.root,
            textvariable=self.cal_var,
            fg="#ffe082",
            bg="#263238",
            font=("Consolas", 10, "bold"),
            padx=8,
            pady=5,
            anchor="w",
        )
        self.cal_label.pack(fill="x")

        self.canvas = tk.Canvas(
            self.root,
            width=96 * SCALE,
            height=96 * SCALE,
            bg="#000000",
            highlightthickness=0,
        )
        self.canvas.pack(padx=10, pady=10)

        tk.Label(
            self.root,
            text="C: hieu chuan  |  U: nap NVS ESP32  |  SPACE: lay 8 mau  |  R: lui  |  S: luu anh  |  Q: thoat",
            fg="#aaaaaa",
            bg="#111111",
            font=("Consolas", 9),
            pady=4,
        ).pack()

        self.photo = None
        self.img_item = None

        self.root.bind("<c>", self.start_calibration)
        self.root.bind("<C>", self.start_calibration)
        self.root.bind("<u>", self.push_calibration_to_esp)
        self.root.bind("<U>", self.push_calibration_to_esp)
        self.root.bind("<space>", self.trigger_capture)
        self.root.bind("<r>", self.redo_prev_step)
        self.root.bind("<R>", self.redo_prev_step)
        self.root.bind("<s>", self.save_snapshot)
        self.root.bind("<S>", self.save_snapshot)
        self.root.bind("<q>", lambda _: self.close())
        self.root.bind("<Q>", lambda _: self.close())
        self.root.bind("<Escape>", self.on_escape)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

        self.thread = threading.Thread(target=self.reader_loop, daemon=True)
        self.thread.start()
        self.root.after(15, self.update_ui)

    def _load_calibration(self):
        if not CAL_PATH.exists():
            return None
        try:
            data = json.loads(CAL_PATH.read_text(encoding="utf-8"))
            for key, _, _ in CAL_STEPS:
                if key not in data:
                    return None
            return data
        except Exception:
            return None

    def _classify_with_cal(self, x: float, y: float) -> int:
        cal = self.cal_data
        if not cal:
            return 0
        cx, cy = cal["center"]
        d_center = ((x - cx) ** 2 + (y - cy) ** 2) ** 0.5
        dir_dists = {}
        for dir_id, name in ((1, "up"), (2, "down"), (3, "left"), (4, "right")):
            ax, ay = cal[name]
            if ((ax - cx) ** 2 + (ay - cy) ** 2) < 9.0:
                continue
            dir_dists[dir_id] = ((x - ax) ** 2 + (y - ay) ** 2) ** 0.5
        if not dir_dists:
            return 0
        r = OFF_RATIO if self.cal_cur_dir in dir_dists else ON_RATIO
        eff_center = d_center * ((1.0 - r) / r)
        best_dir, best_dist = min(dir_dists.items(), key=lambda kv: kv[1])
        if eff_center <= best_dist:
            return 0
        if self.cal_cur_dir in dir_dists and self.cal_cur_dir != best_dir:
            if dir_dists[self.cal_cur_dir] <= best_dist + 1.5:
                return self.cal_cur_dir
        return best_dir

    def start_calibration(self, _event=None):
        self.cal_active = True
        self.cal_capturing = False
        self.cal_step_idx = 0
        self.cal_temp = {}
        self.cal_xs = []
        self.cal_ys = []
        self.cal_label.config(fg="#ffe082", bg="#37474f")
        self._update_cal_prompt()

    def _update_cal_prompt(self):
        if not self.cal_active:
            return
        name, text, _ = CAL_STEPS[self.cal_step_idx]
        step_num = self.cal_step_idx + 1
        if self.cal_capturing:
            self.cal_var.set(
                f"[CAL {step_num}/5 - {name.upper()}] Dang lay mau: {len(self.cal_xs)}/{SAMPLES_PER_POINT}..."
            )
        else:
            self.cal_var.set(
                f"[CAL {step_num}/5 - {name.upper()}] {text}  ->  bam SPACE de lay {SAMPLES_PER_POINT} mau"
            )

    def trigger_capture(self, _event=None):
        if not self.cal_active or self.cal_capturing:
            return
        self.cal_capturing = True
        self.cal_xs = []
        self.cal_ys = []
        self._update_cal_prompt()

    def redo_prev_step(self, _event=None):
        if not self.cal_active:
            return
        if self.cal_capturing:
            self.cal_capturing = False
            self.cal_xs = []
            self.cal_ys = []
        elif self.cal_step_idx > 0:
            self.cal_step_idx -= 1
            key, _, _ = CAL_STEPS[self.cal_step_idx]
            self.cal_temp.pop(key, None)
        self._update_cal_prompt()

    def on_escape(self, _event=None):
        if self.cal_active:
            self.cal_active = False
            self.cal_capturing = False
            self.cal_label.config(fg="#ffe082", bg="#263238")
            self.cal_var.set("Da huy hieu chuan  |  Bam C de bat dau lai")
        else:
            self.close()

    def _send_serial_cmd(self, cmd: str) -> bool:
        with self.ser_lock:
            if self.ser is None or not self.ser.is_open:
                return False
            try:
                self.ser.write((cmd.rstrip("\r\n") + "\n").encode("ascii"))
                self.ser.flush()
                return True
            except Exception:
                return False

    def _sync_cal_to_esp(self, cal: dict) -> bool:
        if not cal:
            return False
        try:
            cx, cy = cal["center"]
            lx, ly = cal["left"]
            rx, ry = cal["right"]
            ux, uy = cal["up"]
            dx, dy = cal["down"]
        except Exception:
            return False
        cmd = f"CAL,{cx:.1f},{cy:.1f},{lx:.1f},{ly:.1f},{rx:.1f},{ry:.1f},{ux:.1f},{uy:.1f},{dx:.1f},{dy:.1f}"
        return self._send_serial_cmd(cmd)

    def push_calibration_to_esp(self, _event=None):
        if not self.cal_data:
            self.cal_label.config(fg="#ffcc80", bg="#6d4c41")
            self.cal_var.set("Chua co directions.json! Hay bam C de hieu chuan 5 diem truoc.")
            return
        if self._sync_cal_to_esp(self.cal_data):
            self.cal_label.config(fg="#b9f6ca", bg="#1b5e20")
            self.cal_var.set("DA NAP 5 diem hieu chuan vao Flash NVS cua ESP32-S3! (nghe 2 bip)")
        else:
            self.cal_label.config(fg="#ffcc80", bg="#6d4c41")
            self.cal_var.set("Chua ket noi duoc ESP32-S3 tren cong COM de nap NVS.")

    def _finish_calibration(self):
        result = dict(self.cal_temp)
        result["coord_size"] = [self.last_dims[0], self.last_dims[1]]
        result["on_ratio"] = ON_RATIO
        result["off_ratio"] = OFF_RATIO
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
        cx, cy = result["center"]
        min_span = 12.0 if self.last_dims[0] >= 200 else 8.0
        weak = []
        for k, _, badge in CAL_STEPS[1:]:
            vx, vy = result[k][0] - cx, result[k][1] - cy
            if (vx * vx + vy * vy) ** 0.5 < min_span:
                weak.append(badge)
        sync_tag = " + DA NAP NVS ESP32-S3" if synced else ""
        if weak:
            self.cal_label.config(fg="#ffcc80", bg="#6d4c41")
            self.cal_var.set(
                f"DA LUU{sync_tag} nhung {','.join(weak)} qua gan C (<{int(min_span)}px)! Nhan C lay lai."
            )
        else:
            self.cal_label.config(fg="#b9f6ca", bg="#1b5e20")
            self.cal_var.set(
                f"DA LUU directions.json{sync_tag}! C={result['center']} L={result['left']} R={result['right']} U={result['up']} D={result['down']}"
            )
        print("Saved directions.json:", result, "| NVS synced:", synced)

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
            self.error_msg = (
                f"Khong mo duoc {self.port}: {e}\n"
                "Hay dong Serial Monitor trong VS Code roi chay lai."
            )
            return

        rx = bytearray()
        with self.ser_lock:
            self.ser = ser
        try:
            ser.reset_input_buffer()
            self._send_serial_cmd("PREVIEW,1")
            last_rx_time = time.monotonic()
            last_preview_req = time.monotonic()
            got_frame = False
            did_reset_kick = False
            while not self.stop_event.is_set():
                waiting = ser.in_waiting
                chunk = ser.read(max(waiting, 512))
                now_m = time.monotonic()
                if chunk:
                    rx.extend(chunk)
                    last_rx_time = now_m
                elif not did_reset_kick and now_m - last_rx_time > 1.8:
                    # Neu ESP32-S3 bi dung o che do reset/bootloader do mach CH343, tu kich RST nhe 1 lan
                    did_reset_kick = True
                    ser.rts = True
                    time.sleep(0.08)
                    ser.rts = False
                    time.sleep(0.6)
                    self._send_serial_cmd("PREVIEW,1")
                    last_rx_time = time.monotonic()
                    last_preview_req = last_rx_time

                if not got_frame and now_m - last_preview_req > 0.8:
                    self._send_serial_cmd("PREVIEW,1")
                    last_preview_req = now_m

                newest = None
                while True:
                    candidates = []
                    for m_bytes, m_kind in ((MAGIC_RAW, "raw"), (MAGIC_JPG, "jpg"), (MAGIC_JPG_HM, "jpg_hm")):
                        pos = rx.find(m_bytes)
                        if pos >= 0:
                            candidates.append((pos, m_kind))
                    if not candidates:
                        if len(rx) > 3:
                            del rx[:-3]
                        break
                    idx, kind = min(candidates, key=lambda kv: kv[0])

                    if idx > 0:
                        del rx[:idx]

                    if kind in ("jpg", "jpg_hm"):
                        hm_len = HEATMAP_LEN if kind == "jpg_hm" else 0
                        if len(rx) < 4 + HDR_LEN_JPG:
                            break
                        hdr = bytes(rx[4 : 4 + HDR_LEN_JPG])
                        x, y, conf_x100, state, dir_id, w, h, jpg_len = struct.unpack("<hhHBBHHI", hdr)
                        if w == 0 or h == 0 or w > 640 or h > 640 or jpg_len == 0 or jpg_len > 150000:
                            del rx[:4]
                            continue
                        total = 4 + HDR_LEN_JPG + hm_len + jpg_len
                        if len(rx) < total:
                            break
                        hm_bytes = bytes(rx[4 + HDR_LEN_JPG : 4 + HDR_LEN_JPG + hm_len]) if hm_len else None
                        payload = bytes(rx[4 + HDR_LEN_JPG + hm_len : total])
                        del rx[:total]
                        newest = (x, y, conf_x100 / 100.0, state, dir_id, w, h, payload, True, hm_bytes)
                    else:
                        if len(rx) < 4 + HDR_LEN_RAW:
                            break
                        hdr = bytes(rx[4 : 4 + HDR_LEN_RAW])
                        x, y, conf_x100, state, dir_id, w, h = struct.unpack("<hhHBBHH", hdr)
                        if w == 0 or h == 0 or w > 320 or h > 320:
                            del rx[:4]
                            continue
                        total = 4 + HDR_LEN_RAW + w * h
                        if len(rx) < total:
                            break
                        payload = bytes(rx[4 + HDR_LEN_RAW : total])
                        del rx[:total]
                        newest = (x, y, conf_x100 / 100.0, state, dir_id, w, h, payload, False, None)

                if newest is not None:
                    got_frame = True
                    with self.lock:
                        self.latest = newest
        finally:
            self._send_serial_cmd("PREVIEW,0")
            time.sleep(0.05)
            with self.ser_lock:
                self.ser = None
                try:
                    ser.close()
                except Exception:
                    pass

    def save_snapshot(self, _event=None):
        if self.last_raw is None:
            return
        payload, is_jpg = self.last_raw
        w, h = self.last_dims
        if is_jpg:
            out = Path("snapshot.jpg")
            out.write_bytes(payload)
        else:
            out = Path("snapshot.pgm")
            out.write_bytes(f"P5\n{w} {h}\n255\n".encode("ascii") + payload)
        self.status_var.set(f"Da luu anh: {out.resolve()}")

    def update_ui(self):
        if self.error_msg:
            self.status_var.set(self.error_msg)
            self.root.after(400, self.update_ui)
            return

        item = None
        with self.lock:
            if self.latest is not None:
                item = self.latest
                self.latest = None

        if item is not None:
            x, y, conf, state, dir_id, w, h, payload, is_jpg, hm_bytes = item
            self.last_raw = (payload, is_jpg)
            self.last_dims = (w, h)

            now = time.time()
            self.frame_times.append(now)
            self.frame_times = [t for t in self.frame_times if now - t <= 3.0]
            fps = (
                (len(self.frame_times) - 1) / (self.frame_times[-1] - self.frame_times[0])
                if len(self.frame_times) >= 2 and self.frame_times[-1] > self.frame_times[0]
                else 0.0
            )

            # Capture calibration sample if active
            if self.cal_active and self.cal_capturing and state == 1 and conf >= self.conf_min:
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
                        self._update_cal_prompt()
                else:
                    self._update_cal_prompt()

            cw = DISPLAY_SIZE
            ch = DISPLAY_SIZE
            if Image is not None and ImageTk is not None:
                try:
                    if is_jpg:
                        img = Image.open(io.BytesIO(payload))
                    else:
                        img = Image.frombytes("L", (w, h), payload)
                    img = img.resize((cw, ch), Image.Resampling.BILINEAR)
                    self.photo = ImageTk.PhotoImage(img)
                except Exception:
                    self.root.after(15, self.update_ui)
                    return
            else:
                if is_jpg:
                    self.status_var.set("Can cai Pillow de xem JPEG: python -m pip install pillow")
                    self.root.after(200, self.update_ui)
                    return
                pgm = f"P5\n{w} {h}\n255\n".encode("ascii") + payload
                base = tk.PhotoImage(data=pgm, format="PPM")
                disp_scale = 2 if w >= 200 else (4 if w >= 110 else SCALE)
                self.photo = base.zoom(disp_scale, disp_scale)
                cw = w * disp_scale
                ch = h * disp_scale
            # He toa do (x, y) tu firmware: 0..w, 0..h (240x240 cho ban moi, 96x96 cho ban cu)
            coord_w = float(w) if is_jpg else 96.0
            coord_h = float(h) if is_jpg else 96.0
            mx = cw / coord_w
            my = ch / coord_h

            self.canvas.delete("overlay")
            if self.img_item is None or self.canvas.winfo_reqwidth() != cw:
                self.canvas.config(width=cw, height=ch)
            if self.img_item is None:
                self.img_item = self.canvas.create_image(0, 0, image=self.photo, anchor="nw")
            else:
                self.canvas.itemconfig(self.img_item, image=self.photo)

            # Luoi 12x12 cua FOMO: to mau cam/do cho o co xac suat cao de thay truc quan model dang bat o dau
            step_x = cw / 12.0
            step_y = ch / 12.0
            for gy in range(12):
                py_g = (gy + 0.5) * step_y
                for gx in range(12):
                    px_g = (gx + 0.5) * step_x
                    prob = (hm_bytes[gy * 12 + gx] / 255.0) if hm_bytes else 0.0
                    if prob >= 0.40:
                        r_dot = 5
                        c_dot = "#ff1744"
                    elif prob >= 0.15:
                        r_dot = 3
                        c_dot = "#ff9100"
                    elif prob >= 0.05:
                        r_dot = 2
                        c_dot = "#ffd54f"
                    else:
                        r_dot = 1
                        c_dot = "#cccccc"
                    self.canvas.create_oval(
                        px_g - r_dot, py_g - r_dot, px_g + r_dot, py_g + r_dot,
                        fill=c_dot, outline="", tags="overlay"
                    )

            # Center + deadzone box (giong DEADZONE=24 trong 240x240, 12 trong 96x96)
            cx, cy = (coord_w * 0.5) * mx, (coord_h * 0.5) * my
            dz_val = 24.0 if coord_w >= 200.0 else 12.0
            dzx, dzy = dz_val * mx, dz_val * my
            self.canvas.create_rectangle(
                cx - dzx, cy - dzy, cx + dzx, cy + dzy, outline="#00e676", width=1, tags="overlay"
            )
            self.canvas.create_line(cx - 8, cy, cx + 8, cy, fill="#00e676", width=1, tags="overlay")
            self.canvas.create_line(cx, cy - 8, cx, cy + 8, fill="#00e676", width=1, tags="overlay")

            state_char = "T" if state == 1 else ("B" if state == 2 else "L")
            cal_ok_scale = True
            if not self.cal_active and self.cal_data:
                cs = self.cal_data.get("coord_size", [96, 96])
                if abs(cs[0] - coord_w) > 20:
                    cal_ok_scale = False

            if self.cal_data and cal_ok_scale and not self.cal_active:
                if state == 1 and conf >= self.conf_min:
                    self.cal_cur_dir = self._classify_with_cal(x, y)
                elif state == 0:
                    self.cal_cur_dir = 0
                active_dir_id = self.cal_cur_dir
                dir_str = DIR_NAMES.get(active_dir_id, "CENTER")
            else:
                active_dir_id = dir_id
                dir_str = DIR_NAMES.get(dir_id, "CENTER")

            # Draw calibration points (to sang mau xanh la cho diem chuan dang duoc nhan)
            key_by_dir = {0: "center", 1: "up", 2: "down", 3: "left", 4: "right"}
            active_key = key_by_dir.get(active_dir_id) if (not self.cal_active and state in (1, 2)) else None
            pts_to_draw = self.cal_temp if self.cal_active else (self.cal_data if cal_ok_scale and self.cal_data else {})
            for key, _, badge in CAL_STEPS:
                if key in pts_to_draw:
                    px_c, py_c = pts_to_draw[key][0] * mx, pts_to_draw[key][1] * my
                    if self.cal_active:
                        color, w_ring = "#ffd54f", 2
                    elif key == active_key:
                        color, w_ring = "#00e676", 3
                    else:
                        color, w_ring = "#40c4ff", 2
                    self.canvas.create_oval(
                        px_c - 7, py_c - 7, px_c + 7, py_c + 7,
                        outline=color, width=w_ring, tags="overlay"
                    )
                    self.canvas.create_text(
                        px_c + 13, py_c - 10, text=badge,
                        fill=color, font=("Consolas", 10, "bold"), tags="overlay"
                    )
                    if key == active_key and state == 1:
                        self.canvas.create_line(
                            x * mx, y * my, px_c, py_c,
                            fill="#00e676", width=1, dash=(3, 3), tags="overlay"
                        )

            if state == 1:
                px, py = x * mx, y * my
                # Dau cong + vong tron cam/vang giong du an goc
                self.canvas.create_oval(
                    px - 9, py - 9, px + 9, py + 9, outline="#ff9100", width=2, tags="overlay"
                )
                self.canvas.create_line(px - 14, py, px + 14, py, fill="#ffea00", width=2, tags="overlay")
                self.canvas.create_line(px, py - 14, px, py + 14, fill="#ffea00", width=2, tags="overlay")
                self.canvas.create_text(
                    px + 22,
                    max(14, py - 14),
                    text=f"{int(conf * 100)}%",
                    fill="#ffea00",
                    font=("Consolas", 11, "bold"),
                    tags="overlay",
                )
            elif state == 2:
                # Blink hold (state 'B') giong du an goc: vong tron giu vi tri
                px, py = x * mx, y * my
                self.canvas.create_oval(
                    px - 10, py - 10, px + 10, py + 10, outline="#80d8ff", width=2, tags="overlay"
                )
                self.canvas.create_text(
                    px + 22,
                    max(14, py - 14),
                    text="HOLD",
                    fill="#80d8ff",
                    font=("Consolas", 10, "bold"),
                    tags="overlay",
                )

            fmt_tag = f"{w}x{h} JPG" if is_jpg else f"{w}x{h}"
            self.status_var.set(
                f"{state_char} | {fmt_tag} | x={x:3d}, y={y:3d} | conf={conf:.2f} | dir={dir_str:<6} | {fps:.2f} FPS"
            )

        self.root.after(15, self.update_ui)

    def close(self):
        self.stop_event.set()
        self._send_serial_cmd("PREVIEW,0")
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def parse_args(argv):
    p = argparse.ArgumentParser(description="ESP32-S3 OV3660 Live Preview & 5-Point Calibration")
    p.add_argument("port", nargs="?", default="COM7")
    p.add_argument("baud", nargs="?", type=int, default=921600)
    p.add_argument("--conf", type=float, default=0.40, help="Nguong confidence toi thieu khi lay mau")
    return p.parse_args(argv)


if __name__ == "__main__":
    args = parse_args(sys.argv[1:])
    PreviewApp(args.port, args.baud, conf_min=args.conf).run()
