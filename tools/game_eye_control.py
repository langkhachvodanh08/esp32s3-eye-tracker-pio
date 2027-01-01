"""Map ESP32-S3 eye-tracker gaze direction to game arrow keys.

Bo sung theo du an tham khao (s4muela - Arduino Nicla Vision / Edge Impulse FOMO):
  - Hieu chuan 5 diem (center, left, right, up, down) luu vao directions.json
  - Nguong tre (hysteresis): bat huong o 57%, tat huong khi ve duoi 33%
  - Chong nhieu (debounce) theo so frame on dinh (--stable)
  - Ho tro ca che do preview nhi phan (921600) va che do text E,... (115200)
  - Che do --dry-run de kiem tra ma khong bam phim that

Dependencies:
    python -m pip install pyserial pyautogui
Usage:
    python tools/game_eye_control.py COM7 --calibrate   # hieu chuan 5 diem -> directions.json
    python tools/game_eye_control.py COM7               # choi game (dung directions.json neu co)
    python tools/game_eye_control.py COM7 --dry-run     # test in huong, khong bam phim
    python tools/game_eye_control.py COM7 --mode data --baud 115200
"""

from __future__ import annotations

import argparse
import json
import statistics
import struct
import sys
import time
from pathlib import Path

import serial

try:
    import pyautogui
    pyautogui.PAUSE = 0
except Exception:
    pyautogui = None

MAGIC = b"\xaa\x55\xaa\x55"
MAGIC_JPG = b"\xaa\x55\xaa\x56"
MAGIC_JPG_HM = b"\xaa\x55\xaa\x57"
HEADER_LEN = 12
HEADER_LEN_JPG = 16
HEATMAP_LEN = 144
FRAME_BYTES = 96 * 96
DIR_KEYS = {1: "up", 2: "down", 3: "left", 4: "right"}
DIR_NAMES = {0: "CENTER", 1: "UP", 2: "DOWN", 3: "LEFT", 4: "RIGHT"}
DEFAULT_CAL_PATH = Path(__file__).resolve().parent / "directions.json"

# Nguong phan loai theo 5 diem chuan (C, U, D, L, R):
# - Khi diem mat gan diem chuan U/D/L/R hoac vuot qua diem chuan do -> nhan huong ngay.
# - on_ratio=0.42: bat huong khi di qua 42% khoang cach tu C toi diem chuan (gan hon trung diem).
# - off_ratio=0.25: nha ve CENTER khi mat quay ve gan C duoi 25%.
ON_RATIO = 0.42
OFF_RATIO = 0.25


class SerialGazeReader:
    """Doc frame tu ESP32-S3 o che do preview (binary) hoac data (text E,...)."""

    def __init__(self, ser: serial.Serial, mode: str = "preview") -> None:
        self.ser = ser
        self.mode = mode
        self.rx = bytearray()
        self.text_buf = ""

    def read_frames(self) -> list[tuple[int, int, float, int, int]]:
        """Tra ve list cac tuple: (x, y, conf, state, fw_dir)."""
        chunk = self.ser.read(max(self.ser.in_waiting, 512))
        if not chunk:
            return []

        if self.mode == "data":
            return self._parse_text(chunk)
        if self.mode == "preview":
            return self._parse_binary(chunk)

        # mode == "auto": do theo du lieu dau vao
        self.rx.extend(chunk)
        if MAGIC in self.rx or MAGIC_JPG in self.rx or MAGIC_JPG_HM in self.rx:
            self.mode = "preview"
            data = bytes(self.rx)
            self.rx.clear()
            return self._parse_binary(data)
        if b"\nE," in self.rx or self.rx.startswith(b"E,"):
            self.mode = "data"
            data = bytes(self.rx)
            self.rx.clear()
            return self._parse_text(data)
        if len(self.rx) > 32768:
            del self.rx[:-16384]
        return []

    def _parse_binary(self, chunk: bytes) -> list[tuple[int, int, float, int, int]]:
        self.rx.extend(chunk)
        frames: list[tuple[int, int, float, int, int]] = []
        while True:
            candidates = []
            for m_bytes, m_kind in ((MAGIC, "raw"), (MAGIC_JPG, "jpg"), (MAGIC_JPG_HM, "jpg_hm")):
                pos = self.rx.find(m_bytes)
                if pos >= 0:
                    candidates.append((pos, m_kind))
            if not candidates:
                if len(self.rx) > 3:
                    del self.rx[:-3]
                break
            idx, kind = min(candidates, key=lambda kv: kv[0])

            if idx:
                del self.rx[:idx]

            if kind in ("jpg", "jpg_hm"):
                hm_len = HEATMAP_LEN if kind == "jpg_hm" else 0
                if len(self.rx) < 4 + HEADER_LEN_JPG:
                    break
                hdr = bytes(self.rx[4 : 4 + HEADER_LEN_JPG])
                x, y, conf100, state, fw_dir, width, height, jpg_len = struct.unpack("<hhHBBHHI", hdr)
                if width == 0 or height == 0 or width > 640 or height > 640 or jpg_len == 0 or jpg_len > 150000:
                    del self.rx[:4]
                    continue
                packet_len = 4 + HEADER_LEN_JPG + hm_len + jpg_len
                if len(self.rx) < packet_len:
                    break
                del self.rx[:packet_len]
                frames.append((x, y, conf100 / 100.0, state, fw_dir))
            else:
                if len(self.rx) < 4 + HEADER_LEN:
                    break
                hdr = bytes(self.rx[4:16])
                x, y, conf100, state, fw_dir, width, height = struct.unpack("<hhHBBHH", hdr)
                if width == 0 or height == 0 or width > 320 or height > 320:
                    del self.rx[:4]
                    continue
                packet_len = 4 + HEADER_LEN + width * height
                if len(self.rx) < packet_len:
                    break
                del self.rx[:packet_len]
                frames.append((x, y, conf100 / 100.0, state, fw_dir))
        return frames

    def _parse_text(self, chunk: bytes) -> list[tuple[int, int, float, int, int]]:
        self.text_buf += chunk.decode("ascii", errors="ignore")
        if "\n" not in self.text_buf:
            return []
        lines = self.text_buf.split("\n")
        self.text_buf = lines.pop()
        frames: list[tuple[int, int, float, int, int]] = []
        for raw in lines:
            line = raw.strip()
            if not line.startswith("E,"):
                continue
            parts = line.split(",")
            if len(parts) < 6:
                continue
            try:
                x = int(parts[2])
                y = int(parts[3])
                conf = float(parts[4])
                st = 1 if parts[5] == "T" else (2 if parts[5] == "B" else 0)
                frames.append((x, y, conf, st, 0))
            except ValueError:
                continue
        return frames


def load_calibration(path: Path) -> dict | None:
    if not path.exists():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        for key in ("center", "left", "right", "up", "down"):
            if key not in data:
                return None
        return data
    except Exception as e:
        print(f"CANH BAO: khong doc duoc {path}: {e}")
        return None


def classify_with_hysteresis(
    x: float,
    y: float,
    current_dir: int,
    cal: dict,
    on_ratio: float = ON_RATIO,
    off_ratio: float = OFF_RATIO,
) -> int:
    """Phan loai theo 5 diem chuan (C, U, D, L, R):
    Diem mat gan diem chuan nao nhat (hoac vuot qua diem chuan do) se nhan dung huong do.
    """
    cx, cy = cal["center"]
    d_center = ((x - cx) ** 2 + (y - cy) ** 2) ** 0.5

    # Khoang cach Euclidean tu diem mat toi 4 diem chuan U, D, L, R
    dir_dists: dict[int, float] = {}
    for dir_id, name in ((1, "up"), (2, "down"), (3, "left"), (4, "right")):
        ax, ay = cal[name]
        # Bo qua diem chuan bi trung sat tam (< 3 px)
        if ((ax - cx) ** 2 + (ay - cy) ** 2) < 9.0:
            continue
        dir_dists[dir_id] = ((x - ax) ** 2 + (y - ay) ** 2) ** 0.5

    if not dir_dists:
        return 0

    # Chon ranh gioi giua C va cac diem huong theo on_ratio (khi dang CENTER) / off_ratio (khi dang giu huong)
    r = off_ratio if current_dir in dir_dists else on_ratio
    r = min(max(r, 0.10), 0.90)
    eff_center = d_center * ((1.0 - r) / r)

    best_dir, best_dist = min(dir_dists.items(), key=lambda kv: kv[1])

    # Neu gan C nhat -> CENTER
    if eff_center <= best_dist:
        return 0

    # Neu dang giu mot huong, chi doi sang huong khac neu huong moi gan hon ro rang (> 1.5 px)
    if current_dir in dir_dists and current_dir != best_dir:
        if dir_dists[current_dir] <= best_dist + 1.5:
            return current_dir

    return best_dir


def open_serial_safe(port: str, baud: int, timeout: float = 0.05) -> serial.Serial:
    """Mo cong COM voi DTR=False, RTS=False de mach CH343 khong treo ESP32-S3."""
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = timeout
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def run_calibration(
    port: str,
    baud: int,
    mode: str,
    conf_min: float,
    cal_path: Path,
    samples_needed: int = 8,
) -> int:
    steps = [
        ("center", "Nhin THANG VAO GIUA man hinh"),
        ("left", "Nhin sang TRAI"),
        ("right", "Nhin sang PHAI"),
        ("up", "Nhin LEN TREN"),
        ("down", "Nhin XUONG DUOI"),
    ]
    result: dict[str, list[float]] = {}

    print(f"Ket noi {port} @ {baud} de hieu chuan 5 diem...")
    with open_serial_safe(port, baud, timeout=0.05) as ser:
        ser.reset_input_buffer()
        reader = SerialGazeReader(ser, mode=mode)
        for name, prompt in steps:
            print(f"\n[{name.upper()}] {prompt}. Bat dau lay {samples_needed} mau sau 1.5s...")
            time.sleep(1.5)
            ser.reset_input_buffer()
            reader.rx.clear()
            reader.text_buf = ""

            xs: list[int] = []
            ys: list[int] = []
            total_frames = 0
            best_conf_seen = 0.0
            deadline = time.monotonic() + 12.0
            while len(xs) < samples_needed and time.monotonic() < deadline:
                for x, y, conf, state, _ in reader.read_frames():
                    total_frames += 1
                    if conf > best_conf_seen:
                        best_conf_seen = conf
                    if state == 1 and conf >= conf_min:
                        xs.append(x)
                        ys.append(y)
                        print(f"  mau {len(xs)}/{samples_needed}: x={x}, y={y}, conf={conf:.2f}")
                        if len(xs) >= samples_needed:
                            break
                time.sleep(0.01)

            if len(xs) < 3:
                print(
                    f"LOI: khong du mau hop le cho huong {name.upper()} "
                    f"(hop le {len(xs)}/{total_frames} frame, mode={reader.mode}, best_conf={best_conf_seen:.2f})."
                )
                if total_frames == 0:
                    print("  -> Khong nhan duoc frame nao. Kiem tra cong COM va --baud (921600 preview / 115200 data).")
                else:
                    print("  -> Camera van dang gui anh, nhung FOMO chua thay mong mat (state=L).")
                    print("  -> Mo preview_camera.py de canh mong mat vao giua khung + du sang truoc khi --calibrate.")
                return 1
            result[name] = [round(statistics.median(xs), 1), round(statistics.median(ys), 1)]

    result["on_ratio"] = ON_RATIO
    result["off_ratio"] = OFF_RATIO
    result["meta"] = {
        "conf_min": conf_min,
        "samples_per_point": samples_needed,
        "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    cal_path.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(f"\nDa luu hieu chuan vao: {cal_path}")
    print(json.dumps(result, indent=2))
    return 0


def parse_args(argv: list[str]) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="ESP32-S3 Eye Tracker Game Controller")
    p.add_argument("port", nargs="?", default="COM7", help="Cong Serial (mac dinh: COM7)")
    p.add_argument("--baud", type=int, default=921600, help="Toc do baud (921600 cho preview, 115200 cho data)")
    p.add_argument("--mode", choices=("auto", "preview", "data"), default="auto", help="Che do giao thuc Serial")
    p.add_argument("--conf", type=float, default=0.40, help="Nguong confidence toi thieu (mac dinh: 0.40)")
    p.add_argument("--stable", type=int, default=1, help="So frame on dinh truoc khi doi phim (mac dinh: 1)")
    p.add_argument("--on-ratio", type=float, default=ON_RATIO, help="Nguong bat theo 5 diem chuan (mac dinh: 0.42)")
    p.add_argument("--off-ratio", type=float, default=OFF_RATIO, help="Nguong nha ve CENTER (mac dinh: 0.25)")
    p.add_argument("--cal-file", type=Path, default=DEFAULT_CAL_PATH, help="File hieu chuan directions.json")
    p.add_argument("--calibrate", action="store_true", help="Chay hieu chuan 5 diem va luu directions.json")
    p.add_argument("--dry-run", action="store_true", help="Chi in huong nhin, khong gui phim mui ten that")
    return p.parse_args(argv)


def main(argv: list[str]) -> int:
    args = parse_args(argv)

    if args.calibrate:
        return run_calibration(args.port, args.baud, args.mode, args.conf, args.cal_file)

    if not args.dry_run and pyautogui is None:
        print("LOI: chua cai pyautogui. Hay chay: python -m pip install pyautogui (hoac them --dry-run)")
        return 1

    cal = load_calibration(args.cal_file)
    if cal:
        on_r = args.on_ratio
        off_r = args.off_ratio
        print(f"Da nap hieu chuan: {args.cal_file} (hysteresis ON={on_r:.2f}, OFF={off_r:.2f})")
    else:
        print(f"Chua co {args.cal_file} -> dung huong tu firmware (khuyen nghi chay --calibrate de chinh xac hon).")

    mode_label = "DRY-RUN (khong bam phim)" if args.dry_run else "GAME CONTROL (gui phim mui ten)"
    print(f"Ket noi {args.port} @ {args.baud} | mode={args.mode} | {mode_label}")
    print("Nhan Ctrl+C de thoat va nha tat ca phim.")

    current_dir = 0
    candidate = 0
    candidate_count = 0
    held_key: str | None = None
    last_frame_time = time.monotonic()

    try:
        with open_serial_safe(args.port, args.baud, timeout=0.05) as ser:
            ser.reset_input_buffer()
            reader = SerialGazeReader(ser, mode=args.mode)
            while True:
                for x, y, conf, state, fw_dir in reader.read_frames():
                    last_frame_time = time.monotonic()
                    if state == 1 and conf >= args.conf:
                        if cal:
                            raw_dir = classify_with_hysteresis(
                                x, y, current_dir, cal, on_ratio=args.on_ratio, off_ratio=args.off_ratio
                            )
                        else:
                            raw_dir = fw_dir
                    elif state == 2:
                        # Giu trang thai khi chop mat (blink)
                        raw_dir = current_dir
                    else:
                        raw_dir = 0

                    if raw_dir == candidate:
                        candidate_count += 1
                    else:
                        candidate = raw_dir
                        candidate_count = 1

                    if candidate_count >= args.stable:
                        current_dir = candidate
                        desired_key = DIR_KEYS.get(current_dir)
                    else:
                        desired_key = held_key

                    if desired_key != held_key:
                        if not args.dry_run and pyautogui is not None:
                            if held_key:
                                pyautogui.keyUp(held_key)
                            if desired_key:
                                pyautogui.keyDown(desired_key)
                        held_key = desired_key
                        print(
                            f"gaze={DIR_NAMES.get(current_dir, '?'):<6} "
                            f"key={held_key or 'released':<8} "
                            f"x={x:2d} y={y:2d} conf={conf:.2f}"
                        )
                    elif args.dry_run:
                        st_ch = "T" if state == 1 else ("B" if state == 2 else "L")
                        print(
                            f"[{st_ch}] x={x:2d} y={y:2d} conf={conf:.2f} -> dir={DIR_NAMES.get(raw_dir, '?'):<6} (hold={held_key or 'none'})"
                        )

                if held_key and time.monotonic() - last_frame_time > 0.6:
                    if not args.dry_run and pyautogui is not None:
                        pyautogui.keyUp(held_key)
                    held_key = None
                    current_dir = candidate = candidate_count = 0
                    print("Mat tin hieu > 0.6s -> da nha phim")
                time.sleep(0.005)
    except KeyboardInterrupt:
        print("\nDang dung...")
    except Exception as e:
        print(f"LOI: {e}")
        return 1
    finally:
        if not args.dry_run and pyautogui is not None:
            for key in DIR_KEYS.values():
                try:
                    pyautogui.keyUp(key)
                except Exception:
                    pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
