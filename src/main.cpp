/*
 * ESP32-S3-N16R8 + Camera OV3660 + Edge Impulse FOMO + BLE HID EyeMouse
 * =====================================================================
 * Buoc 1 — Dieu khien truc tiep may tinh bang / dien thoai Android (va PC)
 * bang CHUYEN DONG MAT + CHOP MAT CO CHU DICH qua Bluetooth (BLE HID Mouse),
 * KHONG can cai app nhan dien camera tren may tinh bang.
 *
 * Tinh nang:
 *   1. BLE HID Mouse ("ESP32-S3 EyeMouse") dung API BLE v4.0 co san tren ESP32-S3:
 *      - Task 50 Hz tren Core 0 noi suy con tro chuot muot 50 FPS (du FOMO chay 5.37 FPS).
 *      - Tu dong tinh huong theo 5 diem chuan (C, L, R, U, D) luu trong Flash NVS.
 *      - Vung chet o tam (35%) + duong cong gia toc muot -> de can chinh nut nho.
 *   2. Nhan dien chop mat co chu dich (dong bang con tro ngay khi bat dau nham mat):
 *      - < 450 ms       : chop mat tu nhien -> bo qua (chong click nham).
 *      - 450 .. 1499 ms : CLICK CHUOT TRAI (chon nut) + 1 bip ngan.
 *      - 1500 .. 2999ms : CLICK CHUOT PHAI (nut BACK tren Android) + 2 bip ngan.
 *      - >= 3000 ms     : TAM DUNG / BAT LAI chuot (Pause/Resume) + 1 bip dai.
 *   3. Che do Preview / Hieu chuan linh hoat KHONG CAN NAP LAI CODE:
 *      - Mac dinh khi cap nguon: chay BLE EyeMouse (5.37 FPS).
 *      - Khi mo preview_camera.py tren PC (921600 baud): gui lenh "PREVIEW,1\n" de bat
 *        stream anh 240x240 JPG + heatmap 12x12, va gui "CAL,cx,cy,lx,ly,rx,ry,ux,uy,dx,dy\n"
 *        de luu vinh vien 5 diem chuan vao Flash NVS cua ESP32-S3.
 *      - Dong preview_camera.py -> gui "PREVIEW,0\n" quay lai BLE EyeMouse tuc thi.
 *   4. Ho tro coi Buzzer phan hoi (tuy chon) tren GPIO 1 (khong dung chan camera/PSRAM).
 */

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include <BLE.h>
#include <hid/HIDTypes.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "camera_pins.h"
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"

// === Cau hinh chung ===
#define SERIAL_BAUD           921600
#define FRAME_W               240
#define FRAME_H               240
#define PREVIEW_JPEG_QUALITY  80
#define MODEL_IMAGE_W         EI_CLASSIFIER_INPUT_WIDTH
#define MODEL_IMAGE_H         EI_CLASSIFIER_INPUT_HEIGHT

// Buzzer tuy chon (noi chan + vao GPIO 1, chan - vao GND; khong co van chay binh thuong)
#define BUZZER_ENABLED        1
#define BUZZER_PIN            1
#define BOOT_BUTTON_PIN       0  // Bam ngan nut BOOT sau khi khoi dong de Pause/Resume chuot

// === Thong so FOMO sub-cell + SingleObjectTracker (toi uu do nhay 5 FPS) ===
#define MIN_CONFIDENCE        0.40f
#define NEIGHBOR_MIN          0.05f
#define ALPHA_POS             0.92f
#define ALPHA_VEL             0.30f
#define MAX_MISSED_FRAMES     2
#define MAX_MATCH_DISTANCE    110.0f
#define REACQUIRE_DISTANCE    24.0f

// === Thong so BLE Mouse 50 Hz ===
#define MOUSE_DEADZONE        0.40f  // Trong 40% vung tam -> chuot dung yen tuyet doi
#define MOUSE_MIN_SPEED       1.5f   // px / 20ms (khi liec nhe -> can nut nho)
#define MOUSE_MAX_SPEED       9.0f   // px / 20ms (khi liec manh -> luot nhanh man hinh)
#define POST_CLICK_FREEZE_MS  350    // Giu yen chuot 350ms sau khi mo mat click

#ifndef BLE_APPEARANCE_HID_MOUSE
#define BLE_APPEARANCE_HID_MOUSE 0x03C2
#endif

// === Nguong thoi gian chop mat (ms) ===
#define BLINK_CLICK_MIN_MS    450
#define BLINK_CLICK_MAX_MS    1500
#define BLINK_BACK_MAX_MS     3000
#define BLINK_PAUSE_MS        3000

// ---------------------------------------------------------------------------
// 5 diem chuan hieu chuan (he 240x240) — luu trong Flash NVS
// ---------------------------------------------------------------------------
struct GazeCalibration {
    float cx = 124.5f, cy = 112.5f;
    float lx = 101.0f, ly = 110.0f;
    float rx = 145.0f, ry = 118.0f;
    float ux = 126.0f, uy = 107.0f;
    float dx = 124.0f, dy = 129.0f;
};

static GazeCalibration g_cal;
static Preferences prefs;
static portMUX_TYPE g_state_mux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t model_image[MODEL_IMAGE_W * MODEL_IMAGE_H];

// Trang thai chia se giua Core 1 (FOMO) va Core 0 (BLE Mouse 50 Hz + Preview TX)
// g_preview_mode: 0 = BLE only (text), 1 = Preview/Cal (tam dung BLE), 2 = Live HUD + BLE dong thoi
static volatile bool g_ble_connected = false;
static volatile bool g_mouse_paused = false;
static volatile uint8_t g_preview_mode = 0;
static volatile float g_mouse_vx = 0.0f;
static volatile float g_mouse_vy = 0.0f;
static volatile uint8_t g_pending_click = 0; // 1 = left click, 2 = right click (Android Back)

// ---------------------------------------------------------------------------
// Buzzer helper (khong chan luong FOMO)
// ---------------------------------------------------------------------------
static void beep_pattern(int count, int on_ms, int freq = 2400)
{
#if BUZZER_ENABLED
    for (int i = 0; i < count; i++) {
        tone(BUZZER_PIN, freq, on_ms);
        delay(on_ms + 45);
    }
    noTone(BUZZER_PIN);
#else
    (void)count;
    (void)on_ms;
    (void)freq;
#endif
}

// ---------------------------------------------------------------------------
// Luu / doc 5 diem chuan trong Flash NVS
// ---------------------------------------------------------------------------
static void load_calibration_nvs()
{
    if (!prefs.begin("eyecal", true)) return;
    if (prefs.getBool("valid", false)) {
        g_cal.cx = prefs.getFloat("cx", g_cal.cx);
        g_cal.cy = prefs.getFloat("cy", g_cal.cy);
        g_cal.lx = prefs.getFloat("lx", g_cal.lx);
        g_cal.ly = prefs.getFloat("ly", g_cal.ly);
        g_cal.rx = prefs.getFloat("rx", g_cal.rx);
        g_cal.ry = prefs.getFloat("ry", g_cal.ry);
        g_cal.ux = prefs.getFloat("ux", g_cal.ux);
        g_cal.uy = prefs.getFloat("uy", g_cal.uy);
        g_cal.dx = prefs.getFloat("dx", g_cal.dx);
        g_cal.dy = prefs.getFloat("dy", g_cal.dy);
    }
    prefs.end();
}

static void save_calibration_nvs(const GazeCalibration &cal)
{
    portENTER_CRITICAL(&g_state_mux);
    g_cal = cal;
    portEXIT_CRITICAL(&g_state_mux);

    if (!prefs.begin("eyecal", false)) return;
    prefs.putFloat("cx", cal.cx);
    prefs.putFloat("cy", cal.cy);
    prefs.putFloat("lx", cal.lx);
    prefs.putFloat("ly", cal.ly);
    prefs.putFloat("rx", cal.rx);
    prefs.putFloat("ry", cal.ry);
    prefs.putFloat("ux", cal.ux);
    prefs.putFloat("uy", cal.uy);
    prefs.putFloat("dx", cal.dx);
    prefs.putFloat("dy", cal.dy);
    prefs.putBool("valid", true);
    prefs.end();
}

// ---------------------------------------------------------------------------
// BLE HID Mouse (Arduino-ESP32 v4.0 native BLE API — 3-button relative mouse)
// ---------------------------------------------------------------------------
static const uint8_t REPORT_ID_MOUSE = 1;

static const uint8_t kMouseReportMap[] = {
    USAGE_PAGE(1),      0x01,  // Generic Desktop
    USAGE(1),           0x02,  // Mouse
    COLLECTION(1),      0x01,  // Application
    REPORT_ID(1),       REPORT_ID_MOUSE,
    USAGE(1),           0x01,  //   Pointer
    COLLECTION(1),      0x00,  //   Physical

    // 3 buttons: Left (bit 0), Right / Android Back (bit 1), Middle (bit 2)
    USAGE_PAGE(1),      0x09,
    USAGE_MINIMUM(1),   0x01,
    USAGE_MAXIMUM(1),   0x03,
    LOGICAL_MINIMUM(1), 0x00,
    LOGICAL_MAXIMUM(1), 0x01,
    REPORT_SIZE(1),     0x01,
    REPORT_COUNT(1),    0x03,
    HIDINPUT(1),        0x02,

    // 5-bit padding
    REPORT_SIZE(1),     0x05,
    REPORT_COUNT(1),    0x01,
    HIDINPUT(1),        0x01,

    // X, Y relative (-127..127)
    USAGE_PAGE(1),      0x01,
    USAGE(1),           0x30,
    USAGE(1),           0x31,
    LOGICAL_MINIMUM(1), 0x81,
    LOGICAL_MAXIMUM(1), 0x7F,
    REPORT_SIZE(1),     0x08,
    REPORT_COUNT(1),    0x02,
    HIDINPUT(1),        0x06,

    // Vertical scroll wheel (-127..127)
    USAGE(1),           0x38,
    LOGICAL_MINIMUM(1), 0x81,
    LOGICAL_MAXIMUM(1), 0x7F,
    REPORT_SIZE(1),     0x08,
    REPORT_COUNT(1),    0x01,
    HIDINPUT(1),        0x06,

    END_COLLECTION(0),
    END_COLLECTION(0)
};

struct __attribute__((packed)) MouseReport {
    uint8_t buttons;
    int8_t x;
    int8_t y;
    int8_t wheel;
};

static BLECharacteristic g_input_mouse;
static BLEHIDDevice *g_hid_device = nullptr;

static void send_mouse_report(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel = 0)
{
    if (!g_ble_connected) return;
    MouseReport rpt = { buttons, dx, dy, wheel };
    g_input_mouse.setValue(reinterpret_cast<uint8_t *>(&rpt), sizeof(rpt));
    g_input_mouse.notify();
}

static bool init_ble_mouse()
{
    BTStatus status = BLE.begin("ESP32-S3 EyeMouse");
    if (!status) {
        Serial.printf("ERR: BLE init failed: %s\n", status.toString());
        return false;
    }

    BLESecurity sec = BLE.getSecurity();
    sec.setIOCapability(BLEIOCapability::NoInputNoOutput);
    sec.setAuthenticationMode(true, false, true); // bonding + LE Secure Connections, no PIN

    BLEServer server = BLE.createServer();
    server.onConnect([](BLEServer, const BLEConnInfo &conn) {
        g_ble_connected = true;
        if (g_preview_mode == 0) {
            Serial.printf("BLE connected: %s\n", conn.getAddress().toString().c_str());
        }
    });
    server.onDisconnect([](BLEServer, const BLEConnInfo &, uint8_t reason) {
        g_ble_connected = false;
        if (g_preview_mode == 0) {
            Serial.printf("BLE disconnected (0x%02X), re-advertising...\n", reason);
        }
        BLE.startAdvertising();
    });

    g_hid_device = new BLEHIDDevice(server);
    g_hid_device->manufacturer("ESP32-S3 EyeTracker");
    g_hid_device->pnp(0x02, 0x303A, 0x8001, 0x0100);
    g_hid_device->hidInfo(0x00, 0x01);
    g_hid_device->reportMap(kMouseReportMap, sizeof(kMouseReportMap));
    g_hid_device->setBatteryLevel(100);

    g_input_mouse = g_hid_device->inputReport(REPORT_ID_MOUSE);
    server.start();

    BLEAdvertising adv = BLE.getAdvertising();
    adv.setAppearance(BLE_APPEARANCE_HID_MOUSE);
    adv.setScanResponse(true);
    adv.start();
    return true;
}

// Task 50 Hz tren Core 0: gui di chuyen chuot muot & thuc hien click
static void ble_mouse_task(void *param)
{
    (void)param;
    float acc_x = 0.0f;
    float acc_y = 0.0f;

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(20)); // 50 Hz

        if (!g_ble_connected || g_mouse_paused || g_preview_mode == 1) {
            acc_x = 0.0f;
            acc_y = 0.0f;
            g_pending_click = 0;
            continue;
        }

        uint8_t click_req = 0;
        float vx = 0.0f, vy = 0.0f;
        portENTER_CRITICAL(&g_state_mux);
        click_req = g_pending_click;
        g_pending_click = 0;
        vx = g_mouse_vx;
        vy = g_mouse_vy;
        portEXIT_CRITICAL(&g_state_mux);

        if (click_req == 1 || click_req == 2) {
            // Left click (0x01) hoac Right click / Android Back (0x02)
            uint8_t btn_mask = (click_req == 1) ? 0x01 : 0x02;
            send_mouse_report(btn_mask, 0, 0, 0);
            vTaskDelay(pdMS_TO_TICKS(55));
            send_mouse_report(0x00, 0, 0, 0);
            acc_x = 0.0f;
            acc_y = 0.0f;
            continue;
        }

        acc_x += vx;
        acc_y += vy;
        int ix = (int)acc_x;
        int iy = (int)acc_y;
        if (ix != 0 || iy != 0) {
            if (ix > 40) ix = 40;
            if (ix < -40) ix = -40;
            if (iy > 40) iy = 40;
            if (iy < -40) iy = -40;
            acc_x -= (float)ix;
            acc_y -= (float)iy;
            send_mouse_report(0x00, (int8_t)ix, (int8_t)iy, 0);
        }
    }
}

// ---------------------------------------------------------------------------
// SingleObjectTracker (chong troi + chan nhieu 1 frame)
// ---------------------------------------------------------------------------
struct SingleObjectTracker {
    float x = 0.0f, y = 0.0f;
    float vx = 0.0f, vy = 0.0f;
    float conf = 0.0f;
    bool has_track = false;
    int missed = 0;

    bool has_pending = false;
    float pending_x = 0.0f, pending_y = 0.0f;

    void jump(float nx, float ny, float c) {
        x = nx; y = ny;
        vx = vy = 0.0f;
        conf = c;
        has_track = true;
        missed = 0;
        has_pending = false;
    }

    void update(bool detected, float det_x, float det_y, float det_conf) {
        if (!has_track) {
            if (detected) jump(det_x, det_y, det_conf);
            return;
        }
        if (detected) {
            float dx = det_x - (x + vx);
            float dy = det_y - (y + vy);
            if (dx * dx + dy * dy <= MAX_MATCH_DISTANCE * MAX_MATCH_DISTANCE) {
                vx = ALPHA_VEL * (det_x - x) + (1.0f - ALPHA_VEL) * vx;
                vy = ALPHA_VEL * (det_y - y) + (1.0f - ALPHA_VEL) * vy;
                x = ALPHA_POS * det_x + (1.0f - ALPHA_POS) * x;
                y = ALPHA_POS * det_y + (1.0f - ALPHA_POS) * y;
                conf = det_conf;
                missed = 0;
                has_pending = false;
                return;
            }
            if (has_pending) {
                float px = det_x - pending_x;
                float py = det_y - pending_y;
                if (px * px + py * py <= REACQUIRE_DISTANCE * REACQUIRE_DISTANCE) {
                    jump(det_x, det_y, det_conf);
                    return;
                }
            }
            has_pending = true;
            pending_x = det_x;
            pending_y = det_y;
        }
        vx = vy = 0.0f;
        missed++;
        if (missed > MAX_MISSED_FRAMES) {
            has_track = false;
            has_pending = false;
            conf = 0.0f;
        }
    }

    int state_id() const {
        if (!has_track) return 0;      // L
        return (missed == 0) ? 1 : 2;  // T / B
    }
};

static SingleObjectTracker tracker;

// ---------------------------------------------------------------------------
// Camera OV3660 + FOMO sub-cell inference
// ---------------------------------------------------------------------------
static esp_err_t init_camera()
{
    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;

    config.pin_d0       = CAMERA_PIN_D0;
    config.pin_d1       = CAMERA_PIN_D1;
    config.pin_d2       = CAMERA_PIN_D2;
    config.pin_d3       = CAMERA_PIN_D3;
    config.pin_d4       = CAMERA_PIN_D4;
    config.pin_d5       = CAMERA_PIN_D5;
    config.pin_d6       = CAMERA_PIN_D6;
    config.pin_d7       = CAMERA_PIN_D7;
    config.pin_xclk     = CAMERA_PIN_XCLK;
    config.pin_pclk     = CAMERA_PIN_PCLK;
    config.pin_vsync    = CAMERA_PIN_VSYNC;
    config.pin_href     = CAMERA_PIN_HREF;
    config.pin_sccb_sda = CAMERA_PIN_SIOD;
    config.pin_sccb_scl = CAMERA_PIN_SIOC;
    config.pin_pwdn     = CAMERA_PIN_PWDN;
    config.pin_reset    = CAMERA_PIN_RESET;

    config.xclk_freq_hz = 10000000;
    config.pixel_format = PIXFORMAT_GRAYSCALE;
    config.frame_size   = FRAMESIZE_240X240;
    config.jpeg_quality = 12;

    if (psramFound()) {
        config.fb_count    = 2;
        config.fb_location = CAMERA_FB_IN_PSRAM;
        config.grab_mode   = CAMERA_GRAB_LATEST;
    } else {
        config.fb_count    = 1;
        config.fb_location = CAMERA_FB_IN_DRAM;
        config.grab_mode   = CAMERA_GRAB_WHEN_EMPTY;
    }

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("FATAL: esp_camera_init failed (0x%x)\n", err);
        return err;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s && s->id.PID == OV3660_PID) {
        s->set_vflip(s, 1);
        s->set_hmirror(s, 1);
        s->set_brightness(s, 0);
        s->set_contrast(s, 0);
        s->set_sharpness(s, 1);
        s->set_ae_level(s, -2);
        s->set_gain_ctrl(s, 1);
        s->set_exposure_ctrl(s, 1);
    }
    return ESP_OK;
}

static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr)
{
    for (size_t i = 0; i < length; i++) {
        uint32_t g = model_image[offset + i];
        out_ptr[i] = (float)((g << 16) | (g << 8) | g);
    }
    return 0;
}

static void frame_to_model_image(const camera_fb_t *fb)
{
    const uint8_t *src = fb->buf;
    const size_t src_w = fb->width;
    const size_t src_h = fb->height;
    if (src_w == MODEL_IMAGE_W && src_h == MODEL_IMAGE_H) {
        memcpy(model_image, src, MODEL_IMAGE_W * MODEL_IMAGE_H);
        return;
    }
    const size_t side = (src_w < src_h) ? src_w : src_h;
    const size_t off_x = (src_w - side) / 2;
    const size_t off_y = (src_h - side) / 2;
    for (size_t yy = 0; yy < MODEL_IMAGE_H; yy++) {
        const size_t y0 = off_y + (yy * side) / MODEL_IMAGE_H;
        size_t y1 = off_y + ((yy + 1) * side) / MODEL_IMAGE_H;
        if (y1 <= y0) y1 = y0 + 1;
        if (y1 > src_h) y1 = src_h;
        for (size_t xx = 0; xx < MODEL_IMAGE_W; xx++) {
            const size_t x0 = off_x + (xx * side) / MODEL_IMAGE_W;
            size_t x1 = off_x + ((xx + 1) * side) / MODEL_IMAGE_W;
            if (x1 <= x0) x1 = x0 + 1;
            if (x1 > src_w) x1 = src_w;
            uint32_t sum = 0, cnt = 0;
            for (size_t sy = y0; sy < y1; sy++) {
                const uint8_t *row = src + sy * src_w;
                for (size_t sx = x0; sx < x1; sx++) {
                    sum += row[sx];
                    cnt++;
                }
            }
            model_image[yy * MODEL_IMAGE_W + xx] = (uint8_t)(sum / cnt);
        }
    }
}

static bool run_fomo_subcell(float *out_x, float *out_y, float *out_conf, uint8_t *out_heatmap_144)
{
    *out_x = 0.0f; *out_y = 0.0f; *out_conf = 0.0f;
    if (out_heatmap_144) memset(out_heatmap_144, 0, 144);

    signal_t signal;
    signal.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
    signal.get_data = &ei_camera_get_data;

    ei_impulse_result_t result = { 0 };
    ei_feature_t raw_outputs[1] = { 0 };
    result._raw_outputs = raw_outputs;

    const ei_impulse_t *impulse = ei_default_impulse.impulse;
    EI_IMPULSE_ERROR err = run_classifier_image_quantized(impulse, &signal, &result, false);
    if (err != EI_IMPULSE_OK) {
        if (raw_outputs[0].matrix_i8) {
            delete raw_outputs[0].matrix_i8;
            raw_outputs[0].matrix_i8 = nullptr;
        }
        return false;
    }

    const ei_fill_result_fomo_i8_config_t *cfg = &ei_fill_result_fomo_i8_config_1200977_3;
    const int gw = (int)cfg->out_width;
    const int gh = (int)cfg->out_height;
    const int nc = (int)impulse->label_count + 1;
    const int zp = cfg->zero_point;
    const float sc = cfg->scale;

    uint32_t total_sum = 0;
    for (size_t i = 0; i < MODEL_IMAGE_W * MODEL_IMAGE_H; i++) total_sum += model_image[i];
    const int max_iris_luma = (int)(total_sum / (MODEL_IMAGE_W * MODEL_IMAGE_H)) + 15;

    bool found = false;
    if (raw_outputs[0].matrix_i8 && raw_outputs[0].matrix_i8->buffer) {
        const int8_t *buf = raw_outputs[0].matrix_i8->buffer;
        int peak_r = 0, peak_c = 0;
        float peak = 0.0f;

        for (int r = 0; r < gh; r++) {
            for (int c = 0; c < gw; c++) {
                float p = (float)(buf[(r * gw + c) * nc + 1] - zp) * sc;
                if (p < 0.0f) p = 0.0f;
                if (p > 1.0f) p = 1.0f;
                if (out_heatmap_144) out_heatmap_144[r * gw + c] = (uint8_t)(p * 255.0f + 0.5f);

                uint32_t cell_sum = 0;
                for (int dy = 0; dy < 8; dy++) {
                    const uint8_t *row = model_image + (r * 8 + dy) * MODEL_IMAGE_W + (c * 8);
                    for (int dx = 0; dx < 8; dx++) cell_sum += row[dx];
                }
                if ((int)(cell_sum >> 6) > max_iris_luma) continue;

                if (p > peak) {
                    peak = p; peak_r = r; peak_c = c;
                }
            }
        }

        if (peak >= MIN_CONFIDENCE) {
            float sw = 0.0f, sx = 0.0f, sy = 0.0f;
            const int r0 = (peak_r > 0) ? (peak_r - 1) : 0;
            const int r1 = (peak_r + 1 < gh) ? (peak_r + 1) : (gh - 1);
            const int c0 = (peak_c > 0) ? (peak_c - 1) : 0;
            const int c1 = (peak_c + 1 < gw) ? (peak_c + 1) : (gw - 1);

            for (int rr = r0; rr <= r1; rr++) {
                for (int cc = c0; cc <= c1; cc++) {
                    float w = (float)(buf[(rr * gw + cc) * nc + 1] - zp) * sc;
                    if (w >= NEIGHBOR_MIN) {
                        sw += w;
                        sx += w * ((float)cc + 0.5f);
                        sy += w * ((float)rr + 0.5f);
                    }
                }
            }
            if (sw > 0.0f) {
                *out_x = (sx / sw) * ((float)FRAME_W / (float)gw);
                *out_y = (sy / sw) * ((float)FRAME_H / (float)gh);
                *out_conf = peak;
                found = true;
            }
        }
    }

    if (raw_outputs[0].matrix_i8) {
        delete raw_outputs[0].matrix_i8;
        raw_outputs[0].matrix_i8 = nullptr;
    }
    return found;
}

// ---------------------------------------------------------------------------
// Tinh van toc chuot tu 5 diem chuan + phan loai huong 5 diem
// ---------------------------------------------------------------------------
static void compute_mouse_velocity(float x, float y, float *out_vx, float *out_vy, int *out_dir)
{
    GazeCalibration c;
    portENTER_CRITICAL(&g_state_mux);
    c = g_cal;
    portEXIT_CRITICAL(&g_state_mux);

    // Chuan hoa bat doi xung theo 4 huong da hieu chuan
    float left_span  = fabsf(c.cx - c.lx); if (left_span  < 7.0f) left_span  = 7.0f;
    float right_span = fabsf(c.rx - c.cx); if (right_span < 7.0f) right_span = 7.0f;
    float up_span    = fabsf(c.cy - c.uy); if (up_span    < 7.0f) up_span    = 7.0f;
    float down_span  = fabsf(c.dy - c.cy); if (down_span  < 7.0f) down_span  = 7.0f;

    // Xac dinh chieu duong/am thuc te cua camera so voi 5 diem chuan
    float sign_x = (c.rx >= c.lx) ? 1.0f : -1.0f;
    float sign_y = (c.dy >= c.uy) ? 1.0f : -1.0f;
    float dx = (x - c.cx) * sign_x;
    float dy = (y - c.cy) * sign_y;

    float gx = (dx < 0.0f) ? (dx / left_span) : (dx / right_span);
    float gy = (dy < 0.0f) ? (dy / up_span)   : (dy / down_span);
    if (gx >  1.6f) gx =  1.6f;
    if (gx < -1.6f) gx = -1.6f;
    if (gy >  1.6f) gy =  1.6f;
    if (gy < -1.6f) gy = -1.6f;

    float mag = sqrtf(gx * gx + gy * gy);
    if (mag <= MOUSE_DEADZONE) {
        *out_vx = 0.0f;
        *out_vy = 0.0f;
        *out_dir = 0;
        return;
    }

    float eff = (mag - MOUSE_DEADZONE) / (1.0f - MOUSE_DEADZONE);
    if (eff > 1.4f) eff = 1.4f;
    float spd = MOUSE_MIN_SPEED + (MOUSE_MAX_SPEED - MOUSE_MIN_SPEED) * (eff * eff);

    *out_vx = (gx / mag) * spd;
    *out_vy = (gy / mag) * spd;

    if (fabsf(gx) >= fabsf(gy)) {
        *out_dir = (gx < 0.0f) ? 3 : 4; // LEFT / RIGHT
    } else {
        *out_dir = (gy < 0.0f) ? 1 : 2; // UP / DOWN
    }
}

// ---------------------------------------------------------------------------
// Xu ly chop mat co chu dich (click trai / click phai Back / Pause-Resume)
// ---------------------------------------------------------------------------
static bool g_eyes_closed = false;
static uint32_t g_close_start_ms = 0;
static bool g_pause_triggered = false;
static uint32_t g_post_click_freeze_until = 0;

static void update_blink_gestures(bool eye_open, uint32_t now_ms)
{
    if (!eye_open) {
        if (!g_eyes_closed) {
            g_eyes_closed = true;
            g_close_start_ms = now_ms;
            g_pause_triggered = false;
        } else if (!g_pause_triggered && g_preview_mode != 1 && (now_ms - g_close_start_ms >= BLINK_PAUSE_MS)) {
            g_pause_triggered = true;
            g_mouse_paused = !g_mouse_paused;
            g_post_click_freeze_until = now_ms + POST_CLICK_FREEZE_MS;
            beep_pattern(1, 260, g_mouse_paused ? 1500 : 2600);
            if (g_preview_mode == 0) {
                Serial.printf("BLINK >=3s -> EyeMouse %s\n", g_mouse_paused ? "PAUSED" : "RESUMED");
            }
        }
    } else if (g_eyes_closed) {
        uint32_t dur = now_ms - g_close_start_ms;
        g_eyes_closed = false;
        if (!g_pause_triggered && !g_mouse_paused && g_preview_mode != 1) {
            if (dur >= BLINK_CLICK_MIN_MS && dur < BLINK_CLICK_MAX_MS) {
                portENTER_CRITICAL(&g_state_mux);
                g_pending_click = 1; // Left Click
                portEXIT_CRITICAL(&g_state_mux);
                g_post_click_freeze_until = now_ms + POST_CLICK_FREEZE_MS;
                beep_pattern(1, 65, 2800);
                if (g_preview_mode == 0) {
                    Serial.printf("BLINK %lums -> LEFT CLICK\n", (unsigned long)dur);
                }
            } else if (dur >= BLINK_CLICK_MAX_MS && dur < BLINK_BACK_MAX_MS) {
                portENTER_CRITICAL(&g_state_mux);
                g_pending_click = 2; // Right Click (Android Back)
                portEXIT_CRITICAL(&g_state_mux);
                g_post_click_freeze_until = now_ms + POST_CLICK_FREEZE_MS;
                beep_pattern(2, 60, 2000);
                if (g_preview_mode == 0) {
                    Serial.printf("BLINK %lums -> RIGHT CLICK (BACK)\n", (unsigned long)dur);
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Preview JPEG 240x240 + heatmap 12x12 tren Core 0 (chi bat khi PC gui PREVIEW,1)
// ---------------------------------------------------------------------------
typedef struct {
    int16_t x, y;
    uint16_t conf_x100;
    uint8_t state, dir;
    uint16_t w, h;
    uint8_t heatmap[144];
    uint8_t *pixels;
} preview_packet_t;

static preview_packet_t tx_buf[2];
static int tx_write_idx = 0;
static QueueHandle_t tx_queue = nullptr;
static SemaphoreHandle_t tx_slot_free[2] = { nullptr, nullptr };

static void preview_tx_task(void *param)
{
    (void)param;
    static const uint8_t magic_jpg_hm[4] = { 0xAA, 0x55, 0xAA, 0x57 };
    uint8_t header[16];

    while (true) {
        int idx = -1;
        if (xQueueReceive(tx_queue, &idx, portMAX_DELAY) == pdTRUE) {
            if (idx < 0 || idx > 1) continue;
            const preview_packet_t *pkt = &tx_buf[idx];

            if (g_preview_mode != 0 && pkt->pixels) {
                uint8_t *jpg_buf = nullptr;
                size_t jpg_len = 0;
                bool ok = fmt2jpg(pkt->pixels, (size_t)pkt->w * pkt->h, pkt->w, pkt->h,
                                  PIXFORMAT_GRAYSCALE, PREVIEW_JPEG_QUALITY, &jpg_buf, &jpg_len);
                if (ok && jpg_buf && jpg_len > 0) {
                    uint32_t plen = (uint32_t)jpg_len;
                    memcpy(header + 0, &pkt->x, 2);
                    memcpy(header + 2, &pkt->y, 2);
                    memcpy(header + 4, &pkt->conf_x100, 2);
                    header[6] = pkt->state;
                    header[7] = pkt->dir;
                    memcpy(header + 8, &pkt->w, 2);
                    memcpy(header + 10, &pkt->h, 2);
                    memcpy(header + 12, &plen, 4);

                    Serial.write(magic_jpg_hm, sizeof(magic_jpg_hm));
                    Serial.write(header, sizeof(header));
                    Serial.write(pkt->heatmap, 144);
                    Serial.write(jpg_buf, jpg_len);
                }
                if (jpg_buf) free(jpg_buf);
            }
            xSemaphoreGive(tx_slot_free[idx]);
        }
    }
}

// ---------------------------------------------------------------------------
// Xu ly lenh Serial tu PC (PREVIEW,1 / PREVIEW,0 / CAL,cx,cy,lx,ly,rx,ry,ux,uy,dx,dy)
// ---------------------------------------------------------------------------
static char g_cmd_buf[160];
static size_t g_cmd_len = 0;

static void handle_serial_commands()
{
    while (Serial.available() > 0) {
        char ch = (char)Serial.read();
        if (ch == '\r') continue;
        if (ch == '\n') {
            g_cmd_buf[g_cmd_len] = '\0';
            if (strncmp(g_cmd_buf, "PREVIEW,2", 9) == 0) {
                g_preview_mode = 2; // Live HUD + BLE EyeMouse chay dong thoi
            } else if (strncmp(g_cmd_buf, "PREVIEW,1", 9) == 0) {
                g_preview_mode = 1; // Calibrate / Preview (tam dung BLE chuot)
            } else if (strncmp(g_cmd_buf, "PREVIEW,0", 9) == 0) {
                g_preview_mode = 0;
                Serial.println("OK: PREVIEW OFF -> BLE EyeMouse active");
            } else if (strncmp(g_cmd_buf, "PAUSE,T", 7) == 0) {
                g_mouse_paused = !g_mouse_paused;
                beep_pattern(1, 100, g_mouse_paused ? 1500 : 2600);
            } else if (strncmp(g_cmd_buf, "CAL,", 4) == 0) {
                GazeCalibration nc;
                int n = sscanf(g_cmd_buf + 4, "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f",
                               &nc.cx, &nc.cy, &nc.lx, &nc.ly, &nc.rx, &nc.ry,
                               &nc.ux, &nc.uy, &nc.dx, &nc.dy);
                if (n == 10) {
                    save_calibration_nvs(nc);
                    beep_pattern(2, 70, 2600);
                    if (g_preview_mode == 0) {
                        Serial.println("OK: Saved 5-point calibration to NVS");
                    }
                }
            }
            g_cmd_len = 0;
        } else if (g_cmd_len + 1 < sizeof(g_cmd_buf)) {
            g_cmd_buf[g_cmd_len++] = ch;
        }
    }
}

// ---------------------------------------------------------------------------
// setup() & loop()
// ---------------------------------------------------------------------------
void setup()
{
    Serial.setTxBufferSize(4096);
    Serial.begin(SERIAL_BAUD);
    delay(400);

#if BUZZER_ENABLED
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);
#endif
    pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);

    load_calibration_nvs();

    Serial.println("\n=== ESP32-S3-N16R8 BLE EyeMouse (FOMO Sub-Cell + Blink Control) ===");
    Serial.printf("Heap free: %lu | PSRAM free: %lu\n",
                  (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getFreePsram());
    Serial.printf("Cal NVS: C(%.1f,%.1f) L(%.1f,%.1f) R(%.1f,%.1f) U(%.1f,%.1f) D(%.1f,%.1f)\n",
                  g_cal.cx, g_cal.cy, g_cal.lx, g_cal.ly, g_cal.rx, g_cal.ry,
                  g_cal.ux, g_cal.uy, g_cal.dx, g_cal.dy);

    if (init_camera() != ESP_OK) {
        while (true) delay(1000);
    }

    init_ble_mouse();

    // Cap phat buffer preview trong PSRAM (de bat/tat preview linh hoat khong ton DRAM)
    tx_buf[0].pixels = (uint8_t *)ps_malloc(FRAME_W * FRAME_H);
    tx_buf[1].pixels = (uint8_t *)ps_malloc(FRAME_W * FRAME_H);
    tx_queue = xQueueCreate(2, sizeof(int));
    tx_slot_free[0] = xSemaphoreCreateBinary();
    tx_slot_free[1] = xSemaphoreCreateBinary();
    xSemaphoreGive(tx_slot_free[0]);
    xSemaphoreGive(tx_slot_free[1]);

    xTaskCreatePinnedToCore(ble_mouse_task, "ble_mouse", 4096, nullptr, 2, nullptr, 0);
    xTaskCreatePinnedToCore(preview_tx_task, "preview_tx", 8192, nullptr, 1, nullptr, 0);

    beep_pattern(1, 90, 2400);
    Serial.println("Ready! Pair Bluetooth 'ESP32-S3 EyeMouse' on Android/PC.");
}

void loop()
{
    handle_serial_commands();

    // Bam ngan nut BOOT tren board de Pause / Resume chuot thu cong
    static uint32_t last_btn_ms = 0;
    if (digitalRead(BOOT_BUTTON_PIN) == LOW && millis() - last_btn_ms > 500) {
        last_btn_ms = millis();
        g_mouse_paused = !g_mouse_paused;
        beep_pattern(1, 120, g_mouse_paused ? 1500 : 2600);
        if (g_preview_mode == 0) {
            Serial.printf("BOOT btn -> EyeMouse %s\n", g_mouse_paused ? "PAUSED" : "RESUMED");
        }
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        delay(10);
        return;
    }

    frame_to_model_image(fb);

    uint8_t pmode = g_preview_mode;
    bool do_preview = (pmode != 0);
    int slot_idx = -1;
    if (do_preview && tx_buf[tx_write_idx].pixels) {
        if (xSemaphoreTake(tx_slot_free[tx_write_idx], pdMS_TO_TICKS(200)) == pdTRUE) {
            slot_idx = tx_write_idx;
            if (fb->width == FRAME_W && fb->height == FRAME_H) {
                memcpy(tx_buf[slot_idx].pixels, fb->buf, FRAME_W * FRAME_H);
            }
        }
    }
    esp_camera_fb_return(fb);

    float det_x = 0.0f, det_y = 0.0f, det_conf = 0.0f;
    uint8_t heatmap_144[144];
    bool ok = run_fomo_subcell(&det_x, &det_y, &det_conf, do_preview ? heatmap_144 : nullptr);

    tracker.update(ok, det_x, det_y, det_conf);
    int state = tracker.state_id(); // 1=T, 2=B, 0=L
    uint32_t now_ms = millis();

    // Cap nhat cu chi chop mat co chu dich (click trai / click phai Back / Pause)
    update_blink_gestures(state == 1, now_ms);

    float vx = 0.0f, vy = 0.0f;
    int dir = 0;
    bool frozen_after_click = (int32_t)(g_post_click_freeze_until - now_ms) > 0;
    if (state == 1 && !g_mouse_paused && pmode != 1 && !frozen_after_click) {
        compute_mouse_velocity(tracker.x, tracker.y, &vx, &vy, &dir);
    }
    // Khi mat dang nham (state != 1) hoac paused -> vx=vy=0 (dong bang con tro de click chuan!)
    portENTER_CRITICAL(&g_state_mux);
    g_mouse_vx = vx;
    g_mouse_vy = vy;
    portEXIT_CRITICAL(&g_state_mux);

    int x = (int)(tracker.x + 0.5f);
    int y = (int)(tracker.y + 0.5f);

    if (do_preview && slot_idx >= 0) {
        preview_packet_t *pkt = &tx_buf[slot_idx];
        pkt->x = (int16_t)x;
        pkt->y = (int16_t)y;
        pkt->conf_x100 = (uint16_t)(tracker.conf * 100.0f + 0.5f);
        pkt->state = (uint8_t)state;
        uint8_t dir_byte = (uint8_t)(dir & 0x07);
        if (pmode == 2) {
            dir_byte |= 0x40;
            if (g_ble_connected) dir_byte |= 0x10;
            if (g_mouse_paused)  dir_byte |= 0x20;
        }
        pkt->dir = dir_byte;
        pkt->w = FRAME_W;
        pkt->h = FRAME_H;
        memcpy(pkt->heatmap, heatmap_144, 144);
        tx_write_idx ^= 1;
        xQueueSend(tx_queue, &slot_idx, 0);
    } else if (!do_preview) {
        // In dong trang thai nhe o 921600 baud (tuong thich ca game_eye_control --mode data)
        const char *st_s = (state == 1) ? "T" : ((state == 2) ? "B" : "L");
        Serial.printf("E,%lu,%d,%d,%.2f,%s,ble=%d,vx=%.1f,vy=%.1f%s\n",
                      (unsigned long)now_ms, x, y, tracker.conf, st_s,
                      g_ble_connected ? 1 : 0, vx, vy,
                      g_mouse_paused ? ",PAUSED" : "");
    }
}
