# ESP32-S3-N16R8 + OV3660 + Edge Impulse FOMO Eye Tracker

Dự án nhận diện chuyển động mắt (Eye Tracking) chạy trực tiếp trên **ESP32-S3-N16R8** (16MB Quad Flash, 8MB Octal PSRAM) + Camera **OV3660** + **Edge Impulse FOMO (INT8, ESP-NN SIMD 17.7x speedup)**.

## Cấu trúc dự án
- `platformio.ini`: cấu hình PlatformIO chuẩn N16R8 (`qio_opi`, `-DEI_CLASSIFIER_TFLITE_ENABLE_ESP_NN=1`).
- `src/main.cpp`: firmware đọc trực tiếp FOMO 12x12 heatmap (sub-cell centroid 3x3 `0..240`), `SingleObjectTracker` chống trôi & giữ chớp mắt (`T/B/L`), nén JPEG 240x240 song song trên Core 0 (~5.0-5.37 FPS).
- `src/camera_pins.h`: sơ đồ chân camera `CAMERA_MODEL_ESP32S3_EYE` (tránh GPIO 35/36/37 Octal PSRAM).
- `tools/preview_camera.py`: xem camera trực tiếp 240x240 + lưới heatmap 12x12 + hiệu chuẩn 5 điểm (`C` -> `SPACE`) lưu ra `tools/directions.json`.
- `tools/eye_game.py`: game mê cung điều khiển bằng mắt tích hợp sẵn camera + D-pad.
- `tools/game_eye_control.py`: điều khiển phím mũi tên game ngoài bằng 5 điểm chuẩn (`directions.json`).
- `hardware/generate_esp32s3_mount.py` & `hardware/esp32s3-mount.stl`: ngàm in 3D gọng kính tùy chỉnh cho board ESP32-S3-N16R8 CAM (`29x57 mm`, khe USB-C lệch phải `5 mm`, góc ngước `+14.2 deg`).

## Tải trọn bộ SDK & file in 3D
Xem mục **Releases -> `v1.0.0`** để tải:
- `esp32s3-eye-tracker-pio_source.zip`: toàn bộ thư mục PlatformIO (gồm sẵn `lib/eye_pupil_fomo/` đầy đủ để build ngay).
- `esp32s3_glasses_3d_stl.zip`: đầy đủ 7 file `.stl` gọng kính + ngàm ESP32-S3-N16R8 CAM.
