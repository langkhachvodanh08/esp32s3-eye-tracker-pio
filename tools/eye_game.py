"""Eye Dungeon Game — choi game bang mat truc tiep voi ESP32-S3-N16R8 + OV3660.

Ket hop 2 trong 1 (giong video du an goc tren Hackster):
  - Ben trai: Camera mat truc tiep (240x240 JPG) + 5 diem chuan + D-pad 4 huong.
  - Ben phai: Game me cung nhat kim cuong, ne quai (Slime/Ghost), mo cua qua man.

Dieu khien:
  - Mat (COM7 @ 921600, dung tools/directions.json 5 diem chuan)
  - Hoac phim mui ten / WASD
  - [ / ] : giam / tang do nhay mat (on_ratio) truc tiep
  - R     : choi lai man / restart
  - Q/Esc : thoat

Usage:
    python tools/eye_game.py [COM7] [921600]
"""

from __future__ import annotations

import io
import json
import random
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
DIR_DELTAS = {0: (0, 0), 1: (0, -1), 2: (0, 1), 3: (-1, 0), 4: (1, 0)}
CAL_PATH = Path(__file__).resolve().parent / "directions.json"

# Ban do me cung (13x11): '#' tuong, '.' duong di, 'P' nguoi choi, 'G' kim cuong, 'S' slime, 'E' cua ra
LEVELS = [
    [
        "#############",
        "#P..#...G...#",
        "#.#.#.#####.#",
        "#.#...#...#.#",
        "#.###.#.#.#.#",
        "#G..#...#..G#",
        "###.###.###.#",
        "#...#..S#...#",
        "#.###.#.###.#",
        "#..G..#....E#",
        "#############",
    ],
    [
        "#############",
        "#P....#....G#",
        "#.###.#.###.#",
        "#.#...S...#.#",
        "#.#.#####.#.#",
        "#G..#...#..G#",
        "###.#.#.#.###",
        "#...#.#.#...#",
        "#.###.#.###.#",
        "#..S..#...GE#",
        "#############",
    ],
    [
        "#############",
        "#P..#..G..#E#",
        "#.#.#.###.#.#",
        "#.#...#...#.#",
        "#.#####.###.#",
        "#G..S...S..G#",
        "###.###.###.#",
        "#...#...#...#",
        "#.#.#.#.#.#.#",
        "#G..#...#..G#",
        "#############",
    ],
]

TILE = 44
CAM_SIZE = 280


def load_calibration(path: Path) -> dict | None:
    if not path.exists():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        for k in ("center", "left", "right", "up", "down"):
            if k not in data:
                return None
        return data
    except Exception:
        return None


def classify_5_anchors(
    x: float,
    y: float,
    current_dir: int,
    cal: dict,
    on_ratio: float = 0.42,
    off_ratio: float = 0.25,
) -> int:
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
    r = off_ratio if current_dir in dir_dists else on_ratio
    r = min(max(r, 0.15), 0.85)
    eff_center = d_center * ((1.0 - r) / r)
    best_dir, best_dist = min(dir_dists.items(), key=lambda kv: kv[1])
    if eff_center <= best_dist:
        return 0
    if current_dir in dir_dists and current_dir != best_dir:
        if dir_dists[current_dir] <= best_dist + 1.5:
            return current_dir
    return best_dir


class EyeDungeonApp:
    def __init__(self, port: str, baud: int):
        self.port = port
        self.baud = baud
        self.cal_data = load_calibration(CAL_PATH)
        self.on_ratio = float(self.cal_data.get("on_ratio", 0.42)) if self.cal_data else 0.42
        self.off_ratio = float(self.cal_data.get("off_ratio", 0.25)) if self.cal_data else 0.25
        self.conf_min = 0.40

        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.latest = None
        self.serial_err = None
        self.eye_dir = 0
        self.kb_dir = 0
        self.eye_state = 0
        self.eye_conf = 0.0
        self.eye_xy = (0, 0)
        self.frame_times: list[float] = []

        # Game state
        self.level_idx = 0
        self.score = 0
        self.hearts = 3
        self.invuln_until = 0.0
        self.game_over = False
        self.victory = False
        self.last_player_step = 0.0
        self.last_enemy_step = 0.0
        self.player_step_sec = 0.24  # muot & de dieu khien bang mat
        self.enemy_step_sec = 0.58   # quai di cham hon nguoi choi

        self.walls: set[tuple[int, int]] = set()
        self.gems: set[tuple[int, int]] = set()
        self.total_gems = 0
        self.exit_pos = (11, 9)
        self.player_pos = [1, 1]
        self.player_facing = 4
        self.enemies: list[dict] = []

        self.root = tk.Tk()
        self.root.title("ESP32-S3 Eye Dungeon — Choi Game Bang Mat")
        self.root.configure(bg="#0f111a")
        self.root.resizable(False, False)

        # Header HUD
        top = tk.Frame(self.root, bg="#181b28", padx=12, pady=8)
        top.pack(fill="x")
        self.hud_var = tk.StringVar(value="Dang khoi dong...")
        tk.Label(
            top,
            textvariable=self.hud_var,
            fg="#f8fafc",
            bg="#181b28",
            font=("Consolas", 12, "bold"),
            anchor="w",
        ).pack(side="left")

        self.sens_var = tk.StringVar(value=f"Do nhay: {self.on_ratio:.2f}  ([ / ] de chinh)")
        tk.Label(
            top,
            textvariable=self.sens_var,
            fg="#94a3b8",
            bg="#181b28",
            font=("Consolas", 10),
            anchor="e",
        ).pack(side="right")

        # Main split layout: Left (Eye Cam + D-pad) | Right (Dungeon Game)
        body = tk.Frame(self.root, bg="#0f111a", padx=10, pady=10)
        body.pack()

        left = tk.Frame(body, bg="#0f111a")
        left.pack(side="left", anchor="n", padx=(0, 12))

        self.cam_status_var = tk.StringVar(value=f"Ket noi {port} @ {baud}...")
        tk.Label(
            left,
            textvariable=self.cam_status_var,
            fg="#cbd5e1",
            bg="#1e2233",
            font=("Consolas", 9),
            padx=6,
            pady=4,
            width=36,
            anchor="w",
        ).pack(fill="x")

        self.cam_canvas = tk.Canvas(
            left, width=CAM_SIZE, height=CAM_SIZE, bg="#000000", highlightthickness=1, highlightbackground="#334155"
        )
        self.cam_canvas.pack(pady=(4, 8))
        self.cam_photo = None
        self.cam_img_item = None

        # Big D-pad indicator
        self.dpad_canvas = tk.Canvas(
            left, width=CAM_SIZE, height=160, bg="#151824", highlightthickness=1, highlightbackground="#334155"
        )
        self.dpad_canvas.pack()

        # Right: Dungeon Canvas
        cols = len(LEVELS[0][0])
        rows = len(LEVELS[0])
        self.game_canvas = tk.Canvas(
            body,
            width=cols * TILE,
            height=rows * TILE,
            bg="#141625",
            highlightthickness=2,
            highlightbackground="#334155",
        )
        self.game_canvas.pack(side="left")

        # Footer controls
        tk.Label(
            self.root,
            text="Mat (COM7) hoac Phim mui ten / WASD de di chuyen  |  [ / ]: chinh do nhay  |  R: choi lai  |  Q: thoat",
            fg="#94a3b8",
            bg="#0f111a",
            font=("Consolas", 9),
            pady=6,
        ).pack()

        # Key bindings
        key_map = {
            "<Up>": 1, "<w>": 1, "<W>": 1,
            "<Down>": 2, "<s>": 2, "<S>": 2,
            "<Left>": 3, "<a>": 3, "<A>": 3,
            "<Right>": 4, "<d>": 4, "<D>": 4,
        }
        for k, d in key_map.items():
            self.root.bind(k, lambda _e, dd=d: self._set_kb_dir(dd))
        for k in ("<KeyRelease-Up>", "<KeyRelease-Down>", "<KeyRelease-Left>", "<KeyRelease-Right>",
                  "<KeyRelease-w>", "<KeyRelease-s>", "<KeyRelease-a>", "<KeyRelease-d>"):
            self.root.bind(k, lambda _e: self._set_kb_dir(0))

        self.root.bind("<bracketleft>", lambda _e: self._adj_sens(-0.04))
        self.root.bind("<bracketright>", lambda _e: self._adj_sens(0.04))
        self.root.bind("<r>", lambda _e: self.restart_game())
        self.root.bind("<R>", lambda _e: self.restart_game())
        self.root.bind("<q>", lambda _e: self.close())
        self.root.bind("<Q>", lambda _e: self.close())
        self.root.bind("<Escape>", lambda _e: self.close())
        self.root.protocol("WM_DELETE_WINDOW", self.close)

        self.load_level(0)
        self.thread = threading.Thread(target=self.reader_loop, daemon=True)
        self.thread.start()
        self.root.after(20, self.tick)

    def _set_kb_dir(self, d: int):
        self.kb_dir = d

    def _adj_sens(self, delta: float):
        self.on_ratio = round(min(max(self.on_ratio + delta, 0.22), 0.75), 2)
        self.off_ratio = round(max(self.on_ratio * 0.60, 0.12), 2)
        self.sens_var.set(f"Do nhay: {self.on_ratio:.2f}  ([ / ] de chinh)")

    def load_level(self, idx: int):
        self.level_idx = idx
        grid = LEVELS[idx]
        self.walls.clear()
        self.gems.clear()
        self.enemies.clear()
        for r, row in enumerate(grid):
            for c, ch in enumerate(row):
                if ch == "#":
                    self.walls.add((c, r))
                elif ch == "P":
                    self.player_pos = [c, r]
                elif ch == "G":
                    self.gems.add((c, r))
                elif ch == "E":
                    self.exit_pos = (c, r)
                elif ch == "S":
                    color = "#a855f7" if len(self.enemies) % 2 else "#22c55e"
                    self.enemies.append({"pos": [c, r], "dir": random.choice([1, 2, 3, 4]), "color": color})
        self.total_gems = len(self.gems)
        self.last_player_step = time.monotonic()
        self.last_enemy_step = time.monotonic()

    def restart_game(self):
        self.score = 0
        self.hearts = 3
        self.game_over = False
        self.victory = False
        self.invuln_until = 0.0
        self.load_level(0)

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
            self.serial_err = f"Khong mo duoc {self.port} (dung phim mui ten): {e}"
            return

        rx = bytearray()
        with ser:
            ser.reset_input_buffer()
            try:
                ser.write(b"PREVIEW,1\n")
                ser.flush()
            except Exception:
                pass
            last_rx = time.monotonic()
            last_req = last_rx
            got_frame = False
            kicked = False
            try:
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
                        try:
                            ser.write(b"PREVIEW,1\n")
                            ser.flush()
                        except Exception:
                            pass
                        last_rx = time.monotonic()
                        last_req = last_rx

                    if not got_frame and now_m - last_req > 0.8:
                        try:
                            ser.write(b"PREVIEW,1\n")
                            ser.flush()
                        except Exception:
                            pass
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
                            x, y, c100, st, d_id, w, h, jlen = struct.unpack("<hhHBBHHI", hdr)
                            if w == 0 or h == 0 or w > 640 or h > 640 or jlen == 0 or jlen > 150000:
                                del rx[:4]
                                continue
                            total = 4 + HDR_LEN_JPG + hm_len + jlen
                            if len(rx) < total:
                                break
                            payload = bytes(rx[4 + HDR_LEN_JPG + hm_len : total])
                            del rx[:total]
                            newest = (x, y, c100 / 100.0, st, d_id, w, h, payload, True)
                        else:
                            if len(rx) < 4 + HDR_LEN_RAW:
                                break
                            hdr = bytes(rx[4 : 4 + HDR_LEN_RAW])
                            x, y, c100, st, d_id, w, h = struct.unpack("<hhHBBHH", hdr)
                            if w == 0 or h == 0 or w > 320 or h > 320:
                                del rx[:4]
                                continue
                            total = 4 + HDR_LEN_RAW + w * h
                            if len(rx) < total:
                                break
                            payload = bytes(rx[4 + HDR_LEN_RAW : total])
                            del rx[:total]
                            newest = (x, y, c100 / 100.0, st, d_id, w, h, payload, False)

                    if newest is not None:
                        got_frame = True
                        with self.lock:
                            self.latest = newest
            finally:
                try:
                    ser.write(b"PREVIEW,0\n")
                    ser.flush()
                except Exception:
                    pass

    def _update_camera_ui(self):
        if self.serial_err:
            self.cam_status_var.set(self.serial_err[:42])
            return

        item = None
        with self.lock:
            if self.latest is not None:
                item = self.latest
                self.latest = None

        if item is None:
            return

        x, y, conf, st, d_id, w, h, payload, is_jpg = item
        self.eye_xy = (x, y)
        self.eye_conf = conf
        self.eye_state = st

        now = time.time()
        self.frame_times.append(now)
        self.frame_times = [t for t in self.frame_times if now - t <= 3.0]
        fps = (
            (len(self.frame_times) - 1) / (self.frame_times[-1] - self.frame_times[0])
            if len(self.frame_times) >= 2 and self.frame_times[-1] > self.frame_times[0]
            else 0.0
        )

        coord_w = float(w) if is_jpg else 96.0
        coord_h = float(h) if is_jpg else 96.0
        if self.cal_data and abs(self.cal_data.get("coord_size", [96, 96])[0] - coord_w) <= 20:
            if st == 1 and conf >= self.conf_min:
                self.eye_dir = classify_5_anchors(x, y, self.eye_dir, self.cal_data, self.on_ratio, self.off_ratio)
            elif st == 0:
                self.eye_dir = 0
        else:
            self.eye_dir = d_id if (st == 1 and conf >= self.conf_min) else (self.eye_dir if st == 2 else 0)

        if Image is not None and ImageTk is not None:
            try:
                img = Image.open(io.BytesIO(payload)) if is_jpg else Image.frombytes("L", (w, h), payload)
                img = img.resize((CAM_SIZE, CAM_SIZE), Image.Resampling.BILINEAR)
                self.cam_photo = ImageTk.PhotoImage(img)
                if self.cam_img_item is None:
                    self.cam_img_item = self.cam_canvas.create_image(0, 0, image=self.cam_photo, anchor="nw")
                else:
                    self.cam_canvas.itemconfig(self.cam_img_item, image=self.cam_photo)
            except Exception:
                pass

        self.cam_canvas.delete("ov")
        mx = CAM_SIZE / coord_w
        my = CAM_SIZE / coord_h

        # Ve 5 diem chuan
        if self.cal_data and abs(self.cal_data.get("coord_size", [96, 96])[0] - coord_w) <= 20:
            key_by_dir = {0: "center", 1: "up", 2: "down", 3: "left", 4: "right"}
            act = key_by_dir.get(self.eye_dir) if st in (1, 2) else None
            for k, badge in (("center", "C"), ("up", "U"), ("down", "D"), ("left", "L"), ("right", "R")):
                px, py = self.cal_data[k][0] * mx, self.cal_data[k][1] * my
                col = "#22c55e" if k == act else "#38bdf8"
                self.cam_canvas.create_oval(px - 4, py - 4, px + 4, py + 4, outline=col, width=2, tags="ov")
                self.cam_canvas.create_text(px + 9, py - 6, text=badge, fill=col, font=("Consolas", 8, "bold"), tags="ov")

        if st == 1:
            px, py = x * mx, y * my
            self.cam_canvas.create_line(px - 9, py, px + 9, py, fill="#facc15", width=2, tags="ov")
            self.cam_canvas.create_line(px, py - 9, px, py + 9, fill="#facc15", width=2, tags="ov")
        elif st == 2:
            px, py = x * mx, y * my
            self.cam_canvas.create_oval(px - 7, py - 7, px + 7, py + 7, outline="#38bdf8", width=2, tags="ov")

        st_c = "T" if st == 1 else ("B" if st == 2 else "L")
        self.cam_status_var.set(f"{st_c} | {DIR_NAMES[self.eye_dir]:<6} | {int(conf*100):2d}% | {fps:.1f} FPS")

    def _draw_dpad(self, active_dir: int):
        c = self.dpad_canvas
        c.delete("all")
        cx, cy = CAM_SIZE // 2, 80
        sz = 38
        boxes = {
            1: (cx - sz // 2, cy - sz - 18, cx + sz // 2, cy - 18, "▲"),
            2: (cx - sz // 2, cy + 18, cx + sz // 2, cy + sz + 18, "▼"),
            3: (cx - sz - 18, cy - sz // 2, cx - 18, cy + sz // 2, "◀"),
            4: (cx + 18, cy - sz // 2, cx + sz + 18, cy + sz // 2, "▶"),
            0: (cx - 16, cy - 16, cx + 16, cy + 16, "●"),
        }
        for d_id, (x0, y0, x1, y1, sym) in boxes.items():
            on = active_dir == d_id
            fill = "#facc15" if (on and d_id != 0) else ("#22c55e" if on else "#1e293b")
            fg = "#0f172a" if on else "#64748b"
            c.create_rectangle(x0, y0, x1, y1, fill=fill, outline="#475569", width=2)
            c.create_text((x0 + x1) // 2, (y0 + y1) // 2, text=sym, fill=fg, font=("Consolas", 14, "bold"))

    def _step_game(self, active_dir: int):
        if self.game_over or self.victory:
            return
        now = time.monotonic()

        # Di chuyen nguoi choi
        if active_dir != 0 and now - self.last_player_step >= self.player_step_sec:
            dx, dy = DIR_DELTAS[active_dir]
            nx, ny = self.player_pos[0] + dx, self.player_pos[1] + dy
            self.player_facing = active_dir
            if (nx, ny) not in self.walls:
                self.player_pos = [nx, ny]
                self.last_player_step = now
                if (nx, ny) in self.gems:
                    self.gems.remove((nx, ny))
                    self.score += 100
                if not self.gems and (nx, ny) == self.exit_pos:
                    self.score += 250
                    if self.level_idx + 1 < len(LEVELS):
                        self.load_level(self.level_idx + 1)
                    else:
                        self.victory = True
                    return

        # Di chuyen quai (Slime/Ghost)
        if now - self.last_enemy_step >= self.enemy_step_sec:
            self.last_enemy_step = now
            for e in self.enemies:
                ex, ey = e["pos"]
                # Uu tien giu huong cu, neu dung tuong thi doi huong ngau nhien
                dirs = [e["dir"]] + random.sample([1, 2, 3, 4], 4)
                for d in dirs:
                    dx, dy = DIR_DELTAS[d]
                    nx, ny = ex + dx, ey + dy
                    if (nx, ny) not in self.walls and (nx, ny) != self.exit_pos:
                        e["pos"] = [nx, ny]
                        e["dir"] = d
                        break

        # Kiem tra va cham quai
        if now >= self.invuln_until:
            for e in self.enemies:
                if e["pos"] == self.player_pos:
                    self.hearts -= 1
                    self.invuln_until = now + 1.4
                    if self.hearts <= 0:
                        self.game_over = True
                    break

    def _draw_game(self):
        c = self.game_canvas
        c.delete("all")
        rows = len(LEVELS[self.level_idx])
        cols = len(LEVELS[self.level_idx][0])
        now = time.monotonic()

        # San & tuong da
        for r in range(rows):
            for col in range(cols):
                x0, y0 = col * TILE, r * TILE
                x1, y1 = x0 + TILE, y0 + TILE
                if (col, r) in self.walls:
                    c.create_rectangle(x0, y0, x1, y1, fill="#334155", outline="#1e293b", width=2)
                    c.create_rectangle(x0 + 4, y0 + 4, x1 - 4, y1 - 8, fill="#475569", outline="")
                else:
                    bg = "#171c2e" if (r + col) % 2 == 0 else "#1b2136"
                    c.create_rectangle(x0, y0, x1, y1, fill=bg, outline="#111522")

        # Cua ra (mo khi an het kim cuong)
        ex, ey = self.exit_pos
        ex0, ey0 = ex * TILE + 6, ey * TILE + 6
        ex1, ey1 = (ex + 1) * TILE - 6, (ey + 1) * TILE - 6
        door_open = len(self.gems) == 0
        c.create_rectangle(
            ex0, ey0, ex1, ey1,
            fill="#10b981" if door_open else "#78350f",
            outline="#6ee7b7" if door_open else "#b45309",
            width=3,
        )
        c.create_text(
            (ex0 + ex1) // 2, (ey0 + ey1) // 2,
            text="EXIT" if door_open else "LOCK",
            fill="#ffffff", font=("Consolas", 8, "bold"),
        )

        # Kim cuong
        for gx, gy in self.gems:
            cx, cy = gx * TILE + TILE // 2, gy * TILE + TILE // 2
            pts = [cx, cy - 12, cx + 11, cy, cx, cy + 12, cx - 11, cy]
            c.create_polygon(pts, fill="#38bdf8", outline="#e0f2fe", width=2)

        # Quai Slime/Ghost
        for e in self.enemies:
            mx, my = e["pos"][0] * TILE + TILE // 2, e["pos"][1] * TILE + TILE // 2
            c.create_oval(mx - 14, my - 12, mx + 14, my + 14, fill=e["color"], outline="#f8fafc", width=2)
            c.create_oval(mx - 7, my - 4, mx - 2, my + 1, fill="#0f172a", outline="")
            c.create_oval(mx + 2, my - 4, mx + 7, my + 1, fill="#0f172a", outline="")

        # Nguoi choi (nhap nhay khi dang bat tu sau khi mat tim)
        blink_hide = now < self.invuln_until and int(now * 10) % 2 == 0
        if not blink_hide:
            px, py = self.player_pos[0] * TILE + TILE // 2, self.player_pos[1] * TILE + TILE // 2
            c.create_oval(px - 14, py - 14, px + 14, py + 14, fill="#f59e0b", outline="#fef08a", width=2)
            fdx, fdy = DIR_DELTAS[self.player_facing]
            c.create_oval(px - 3 + fdx * 5, py - 3 + fdy * 5, px + 3 + fdx * 5, py + 3 + fdy * 5, fill="#0f172a")

        # Banner thang / thua
        if self.game_over or self.victory:
            w, h = cols * TILE, rows * TILE
            c.create_rectangle(w // 2 - 170, h // 2 - 55, w // 2 + 170, h // 2 + 55, fill="#0f172a", outline="#facc15", width=3)
            msg = "CHIEN THANG!" if self.victory else "GAME OVER"
            col = "#4ade80" if self.victory else "#f87171"
            c.create_text(w // 2, h // 2 - 16, text=msg, fill=col, font=("Consolas", 20, "bold"))
            c.create_text(w // 2, h // 2 + 18, text=f"Diem: {self.score}  |  Bam R de choi lai", fill="#e2e8f0", font=("Consolas", 11))

        hearts_str = "♥ " * self.hearts + "♡ " * (3 - self.hearts)
        collected = self.total_gems - len(self.gems)
        self.hud_var.set(
            f"MAN {self.level_idx + 1}/{len(LEVELS)}   |   {hearts_str.strip()}   |   KIM CUONG: {collected}/{self.total_gems}   |   DIEM: {self.score}"
        )

    def tick(self):
        self._update_camera_ui()
        active_dir = self.kb_dir if self.kb_dir != 0 else self.eye_dir
        self._draw_dpad(active_dir)
        self._step_game(active_dir)
        self._draw_game()
        self.root.after(25, self.tick)

    def close(self):
        self.stop_event.set()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


if __name__ == "__main__":
    port = sys.argv[1] if len(sys.argv) > 1 else "COM7"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 921600
    EyeDungeonApp(port, baud).run()
