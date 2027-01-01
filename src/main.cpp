/*
 * ESP32-S3-N16R8 + Camera OV3660 + Edge Impulse FOMO Eye Tracker (PlatformIO)
 * Model: "Eye pupil fomo for eye tracking" (Project ID: 1200977, Deploy v8)
 * Input: 96x96 grayscale (9216 pixels) | Output: 12x12 FOMO heatmap ("iris")
 *
 * Da dong bo thuat toan tracking goc tu SamuelAlexander/edge-impulse-fomo-eye-tracker:
 *   1. Doc truc tiep heatmap 12x12 raw (int8) -> bo nguong cung 0.50 cua SDK.
 *   2. Noi suy tam duoi muc o luoi (3x3 probability-weighted sub-cell centroid,
 *      MIN_CONFIDENCE = 0.40, NEIGHBOR_MIN = 0.05) -> toa do muot 0..240 thay vi nhay coc 8px.
 *   3. SingleObjectTracker khong troi (no-drift):
 *      - Loc nhieu EMA (ALPHA_POS=0.70, ALPHA_VEL=0.50)
 *      - Chan phat hien gia 1 frame (MAX_MATCH_DISTANCE=55px, REACQUIRE_DISTANCE=18px)
 *      - Giu vi tri khi chop mat (state 'B', MAX_MISSED_FRAMES=6 ~ 1.2s o 5 FPS)
 *   4. Downsample khu rang cua 240x240 -> 96x96 (box-average) cho FOMO on dinh hon.
 *   5. Gui preview JPEG 240x240 song song tren Core 0 (~5.0 FPS) khong xe hinh.
 */

#include <Arduino.h>
#include <math.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "camera_pins.h"
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"

// - Chay game / du lieu thuan (protocol v1: I,... va E,<ms>,<x>,<y>,<conf>,<T|B|L> o 115200 baud):
//     ENABLE_DATA_OUTPUT = 1, ENABLE_IMAGE_PREVIEW = 0
// - Xem camera 240x240 JPEG + hieu chuan tren PC (921600 baud):
//     ENABLE_DATA_OUTPUT = 0, ENABLE_IMAGE_PREVIEW = 1
#define ENABLE_DATA_OUTPUT   0
#define ENABLE_IMAGE_PREVIEW 1

// 1 = chay ca FOMO khi preview (co dau cong iris)
// 0 = chi xem anh camera thuan
#define PREVIEW_RUN_INFERENCE 1

// Khung chup goc 240x240 (giong cua so vuong 224x224 cua du an goc)
#define FRAME_W 240
#define FRAME_H 240
#define PREVIEW_JPEG_QUALITY 80

#if ENABLE_IMAGE_PREVIEW
#define SERIAL_BAUD 921600
#else
#define SERIAL_BAUD 115200
#endif

// Bat len 1 neu muon in them huong nhin va thoi gian inference (chi khi ENABLE_DATA_OUTPUT = 1)
#define DEBUG_VERBOSE 0

// Kich thuoc anh dau vao cua model (96x96 grayscale)
#define MODEL_IMAGE_W EI_CLASSIFIER_INPUT_WIDTH
#define MODEL_IMAGE_H EI_CLASSIFIER_INPUT_HEIGHT

// === Thong so toi uu do nhay cho 5 FPS tren ESP32-S3 (phan hoi ngay o frame dau, khong moi mat) ===
#define MIN_CONFIDENCE       0.40f  // nguong dinh heatmap FOMO (goc: 0.40)
#define NEIGHBOR_MIN         0.05f  // nguong o lan can 3x3 cho sub-cell centroid (goc: 0.05)
#define ALPHA_POS            0.92f  // nhay tuc thi (92% ngay frame 1, khong bi keo cham tu tu)
#define ALPHA_VEL            0.30f  // it quan tinh de doi huong nhanh
#define MAX_MISSED_FRAMES    2      // ~0.4s giu nhe qua chop mat (tranh bi dinh phim lau)
#define MAX_MATCH_DISTANCE   110.0f // cho phep liec nhanh trai<->phai ngay lap tuc khong bi tre 1 frame
#define REACQUIRE_DISTANCE   24.0f  // px: xac nhan neu co nhay xa bat thuong (>110px)
#define DIR_DEADZONE_PX      16     // px trong he 240x240 (nhay hon)
#define INFO_PERIOD_MS       2000

static uint8_t model_image[MODEL_IMAGE_W * MODEL_IMAGE_H];

// Trang thai tracking (theo SingleObjectTracker cua s4muela)
struct SingleObjectTracker {
    float x = 0.0f;
    float y = 0.0f;
    float vx = 0.0f;
    float vy = 0.0f;
    float conf = 0.0f;
    bool has_track = false;
    int missed = 0;

    bool has_pending = false;
    float pending_x = 0.0f;
    float pending_y = 0.0f;
    float pending_conf = 0.0f;

    void reset() {
        x = y = vx = vy = conf = 0.0f;
        has_track = false;
        missed = 0;
        has_pending = false;
    }

    void jump(float dx_pos, float dy_pos, float c) {
        x = dx_pos;
        y = dy_pos;
        vx = 0.0f;
        vy = 0.0f;
        conf = c;
        has_track = true;
        missed = 0;
        has_pending = false;
    }

    void update(bool detected, float det_x, float det_y, float det_conf) {
        if (!has_track) {
            if (detected) {
                jump(det_x, det_y, det_conf);
            }
            return;
        }

        if (detected) {
            float dx = det_x - (x + vx);
            float dy = det_y - (y + vy);
            if (dx * dx + dy * dy <= MAX_MATCH_DISTANCE * MAX_MATCH_DISTANCE) {
                float ddx = det_x - x;
                float ddy = det_y - y;
                vx = ALPHA_VEL * ddx + (1.0f - ALPHA_VEL) * vx;
                vy = ALPHA_VEL * ddy + (1.0f - ALPHA_VEL) * vy;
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
                    jump(det_x, det_y, det_conf); // xac nhan dao mat that (saccade)
                    return;
                }
            }
            has_pending = true;
            pending_x = det_x;
            pending_y = det_y;
            pending_conf = det_conf;
        }

        // Miss: giu nguyen vi tri (no-drift hold) qua luc chop mat
        vx = 0.0f;
        vy = 0.0f;
        missed++;
        if (missed > MAX_MISSED_FRAMES) {
            has_track = false;
            has_pending = false;
            conf = 0.0f;
        }
    }

    // 1 = T (tracking), 2 = B (blink/hold), 0 = L (lost)
    int state_id() const {
        if (!has_track) return 0;
        return (missed == 0) ? 1 : 2;
    }
};

static SingleObjectTracker tracker;
static int last_dir = 0; // 0=center, 1=up, 2=down, 3=left, 4=right
#if !ENABLE_IMAGE_PREVIEW
static uint32_t last_info_ms = 0;
#endif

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

    // 10 MHz giup OV3660 240x240 khong bi xe hinh DMA/PSRAM khi ESP-NN dang chay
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
    if (s) {
        Serial.printf("Camera sensor PID: 0x%04X\n", s->id.PID);
        if (s->id.PID == OV3660_PID) {
            s->set_vflip(s, 1);         // lat doc lai cho dau thang dung
            s->set_hmirror(s, 1);       // giong du an goc HMIRROR = True
            s->set_brightness(s, 0);
            s->set_contrast(s, 0);      // giu tuong phan tu nhien, tranh chay trang long trang mat
            s->set_sharpness(s, 1);
            s->set_ae_level(s, -2);     // ha phoi sang de tranh loe den ban vao mong mat
            s->set_gain_ctrl(s, 1);
            s->set_exposure_ctrl(s, 1);
        }
    }

    return ESP_OK;
}

// Edge Impulse extract_image_features() doc moi phan tu float duoi dang 0x00RRGGBB
static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr)
{
    for (size_t i = 0; i < length; i++) {
        uint32_t g = model_image[offset + i];
        out_ptr[i] = (float)((g << 16) | (g << 8) | g);
    }
    return 0;
}

// Area-average (box filter) resize 240x240 -> 96x96 cho anh dau vao FOMO sach, khong rang cua
static void frame_to_model_image(const camera_fb_t *fb)
{
    const uint8_t *src = fb->buf;
    const size_t src_w = fb->width;
    const size_t src_h = fb->height;

    if (src_w == MODEL_IMAGE_W && src_h == MODEL_IMAGE_H) {
        memcpy(model_image, src, MODEL_IMAGE_W * MODEL_IMAGE_H);
        return;
    }

    if (src_w > 0 && src_h > 0) {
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

                uint32_t sum = 0;
                uint32_t cnt = 0;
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
    } else {
        memset(model_image, 128, sizeof(model_image));
    }
}

// Chay FOMO va tinh 3x3 sub-cell probability-weighted centroid y het s4muela/firmware/main.py
// Bo sung loc vung toi (chan bat nham vao long trang / vung chay sang 255) va xuat heatmap 12x12
static bool run_fomo_subcell(float *out_x,
                             float *out_y,
                             float *out_conf,
                             uint8_t *out_heatmap_144,
                             uint32_t *out_dsp_ms,
                             uint32_t *out_cls_ms)
{
    *out_x = 0.0f;
    *out_y = 0.0f;
    *out_conf = 0.0f;
    if (out_heatmap_144) {
        memset(out_heatmap_144, 0, 144);
    }

    signal_t signal;
    signal.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE; // 9216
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

    if (out_dsp_ms) *out_dsp_ms = (uint32_t)(result.timing.dsp_us / 1000);
    if (out_cls_ms) *out_cls_ms = (uint32_t)(result.timing.classification_us / 1000);

    const ei_fill_result_fomo_i8_config_t *cfg = &ei_fill_result_fomo_i8_config_1200977_3;
    const int gw = (int)cfg->out_width;   // 12
    const int gh = (int)cfg->out_height;  // 12
    const int nc = (int)impulse->label_count + 1; // 2 (0=background, 1=iris)
    const int zp = cfg->zero_point;       // -128
    const float sc = cfg->scale;          // 0.00390625

    // Tinh do sang trung binh toan khung 96x96 de loai tru vung trang/chay sang
    uint32_t total_sum = 0;
    for (size_t i = 0; i < MODEL_IMAGE_W * MODEL_IMAGE_H; i++) {
        total_sum += model_image[i];
    }
    const int img_mean = (int)(total_sum / (MODEL_IMAGE_W * MODEL_IMAGE_H));
    const int max_iris_luma = img_mean + 15; // mong mat luon toi hon long trang chay sang

    bool found = false;
    if (raw_outputs[0].matrix_i8 && raw_outputs[0].matrix_i8->buffer) {
        const int8_t *buf = raw_outputs[0].matrix_i8->buffer;

        // 1. Tim o dinh (peak) trong heatmap 12x12 cua lop iris (channel 1),
        //    bo qua cac o qua sang (long trang / choi den)
        int peak_r = 0;
        int peak_c = 0;
        float peak = 0.0f;

        for (int r = 0; r < gh; r++) {
            for (int c = 0; c < gw; c++) {
                int loc = (r * gw + c) * nc + 1;
                float p = (float)(buf[loc] - zp) * sc;
                if (p < 0.0f) p = 0.0f;
                if (p > 1.0f) p = 1.0f;
                if (out_heatmap_144) {
                    out_heatmap_144[r * gw + c] = (uint8_t)(p * 255.0f + 0.5f);
                }

                // Do sang trung binh cua o 8x8 tuong ung trong anh 96x96
                uint32_t cell_sum = 0;
                for (int dy = 0; dy < 8; dy++) {
                    const uint8_t *row = model_image + (r * 8 + dy) * MODEL_IMAGE_W + (c * 8);
                    for (int dx = 0; dx < 8; dx++) {
                        cell_sum += row[dx];
                    }
                }
                int cell_mean = (int)(cell_sum >> 6);
                if (cell_mean > max_iris_luma) {
                    continue; // loai bo vung long trang / loe den
                }

                if (p > peak) {
                    peak = p;
                    peak_r = r;
                    peak_c = c;
                }
            }
        }

        // 2. Noi suy sub-cell centroid tren vung 3x3 quanh o dinh
        if (peak >= MIN_CONFIDENCE) {
            float sw = 0.0f;
            float sx = 0.0f;
            float sy = 0.0f;
            const int r0 = (peak_r > 0) ? (peak_r - 1) : 0;
            const int r1 = (peak_r + 1 < gh) ? (peak_r + 1) : (gh - 1);
            const int c0 = (peak_c > 0) ? (peak_c - 1) : 0;
            const int c1 = (peak_c + 1 < gw) ? (peak_c + 1) : (gw - 1);

            for (int rr = r0; rr <= r1; rr++) {
                for (int cc = c0; cc <= c1; cc++) {
                    int loc = (rr * gw + cc) * nc + 1;
                    float w = (float)(buf[loc] - zp) * sc;
                    if (w >= NEIGHBOR_MIN) {
                        sw += w;
                        sx += w * ((float)cc + 0.5f);
                        sy += w * ((float)rr + 0.5f);
                    }
                }
            }

            if (sw > 0.0f) {
                const float cell_w = (float)FRAME_W / (float)gw; // 20.0 px
                const float cell_h = (float)FRAME_H / (float)gh; // 20.0 px
                *out_x = (sx / sw) * cell_w;
                *out_y = (sy / sw) * cell_h;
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

// Map toa do tam mong mat (he 240x240) thanh 5 huong co ban (khi chua co directions.json)
static int classify_direction(int x, int y, int state)
{
    if (state != 1) return 0;

    const int cx = FRAME_W / 2;
    const int cy = FRAME_H / 2;
    const int dx = x - cx;
    const int dy = y - cy;

    if (abs(dx) <= DIR_DEADZONE_PX && abs(dy) <= DIR_DEADZONE_PX) return 0;
    if (dy < -DIR_DEADZONE_PX && abs(dx) <= abs(dy) * 3 / 2) return 1; // up
    if (dy >  DIR_DEADZONE_PX && abs(dx) <= abs(dy) * 3 / 2) return 2; // down
    if (dx < -DIR_DEADZONE_PX && abs(dy) <= abs(dx) * 3 / 2) return 3; // left
    if (dx >  DIR_DEADZONE_PX && abs(dy) <= abs(dx) * 3 / 2) return 4; // right

    return 0;
}

#if DEBUG_VERBOSE
static const char *dir_to_name(int dir)
{
    switch (dir) {
        case 1:  return "UP";
        case 2:  return "DOWN";
        case 3:  return "LEFT";
        case 4:  return "RIGHT";
        default: return "CENTER";
    }
}
#endif

#if ENABLE_IMAGE_PREVIEW
typedef struct {
    int16_t x;
    int16_t y;
    uint16_t conf_x100;
    uint8_t state;
    uint8_t dir;
    uint16_t w;
    uint16_t h;
    uint8_t heatmap[144]; // 12x12 FOMO probability (0..255) de hien thi debug truc tiep
    uint8_t *pixels;      // cap phat trong PSRAM (240x240 = 57.6 KB/slot)
} preview_packet_t;

static preview_packet_t tx_buf[2];
static int tx_write_idx = 0;
static QueueHandle_t tx_queue = nullptr;
static SemaphoreHandle_t tx_slot_free[2] = { nullptr, nullptr };

static void frame_to_preview_image(const camera_fb_t *fb, uint8_t *dst)
{
    if (!dst) return;
    const uint8_t *src = fb->buf;
    const size_t src_w = fb->width;
    const size_t src_h = fb->height;

    if (src_w == FRAME_W && src_h == FRAME_H) {
        memcpy(dst, src, FRAME_W * FRAME_H);
        return;
    }

    const size_t side = (src_w < src_h) ? src_w : src_h;
    const size_t off_x = (src_w - side) / 2;
    const size_t off_y = (src_h - side) / 2;
    for (size_t yy = 0; yy < FRAME_H; yy++) {
        const size_t sy = off_y + (yy * side) / FRAME_H;
        for (size_t xx = 0; xx < FRAME_W; xx++) {
            const size_t sx = off_x + (xx * side) / FRAME_W;
            dst[yy * FRAME_W + xx] = src[sy * src_w + sx];
        }
    }
}

static void preview_tx_task(void *param)
{
    (void)param;
    // Magic 0xAA 0x55 0xAA 0x57 = khung anh JPEG + 144 byte heatmap 12x12
    static const uint8_t magic_jpg_hm[4] = { 0xAA, 0x55, 0xAA, 0x57 };
    uint8_t header[16];

    while (true) {
        int idx = -1;
        if (xQueueReceive(tx_queue, &idx, portMAX_DELAY) == pdTRUE) {
            if (idx < 0 || idx > 1) continue;
            const preview_packet_t *pkt = &tx_buf[idx];

            uint8_t *jpg_buf = nullptr;
            size_t jpg_len = 0;
            bool ok = fmt2jpg(
                pkt->pixels,
                (size_t)pkt->w * (size_t)pkt->h,
                pkt->w,
                pkt->h,
                PIXFORMAT_GRAYSCALE,
                PREVIEW_JPEG_QUALITY,
                &jpg_buf,
                &jpg_len
            );

            if (ok && jpg_buf && jpg_len > 0) {
                uint32_t payload_len = (uint32_t)jpg_len;
                memcpy(header + 0, &pkt->x, 2);
                memcpy(header + 2, &pkt->y, 2);
                memcpy(header + 4, &pkt->conf_x100, 2);
                header[6] = pkt->state;
                header[7] = pkt->dir;
                memcpy(header + 8, &pkt->w, 2);
                memcpy(header + 10, &pkt->h, 2);
                memcpy(header + 12, &payload_len, 4);

                Serial.write(magic_jpg_hm, sizeof(magic_jpg_hm));
                Serial.write(header, sizeof(header));
                Serial.write(pkt->heatmap, 144);
                Serial.write(jpg_buf, jpg_len);
            }
            if (jpg_buf) {
                free(jpg_buf);
            }

            xSemaphoreGive(tx_slot_free[idx]);
        }
    }
}

static void enqueue_preview_frame(int x, int y, float conf, int state, int dir, const uint8_t *heatmap_144)
{
    int idx = tx_write_idx;
    preview_packet_t *pkt = &tx_buf[idx];
    pkt->x = (int16_t)x;
    pkt->y = (int16_t)y;
    pkt->conf_x100 = (uint16_t)(conf * 100.0f + 0.5f);
    pkt->state = (uint8_t)state;
    pkt->dir = (uint8_t)dir;
    pkt->w = FRAME_W;
    pkt->h = FRAME_H;
    if (heatmap_144) {
        memcpy(pkt->heatmap, heatmap_144, 144);
    } else {
        memset(pkt->heatmap, 0, 144);
    }

    tx_write_idx ^= 1;
    xQueueSend(tx_queue, &idx, portMAX_DELAY);
}
#else
// Protocol v1 (s4muela): I,eye-tracker,1,240,240,background/iris va E,<ms>,<x>,<y>,<conf>,<T|B|L>
static void send_serial_frame(uint32_t now_ms, int x, int y, float conf, int state, int dir,
                              uint32_t dsp_ms, uint32_t cls_ms)
{
#if ENABLE_DATA_OUTPUT
    if (now_ms - last_info_ms >= INFO_PERIOD_MS) {
        Serial.printf("I,eye-tracker,1,%d,%d,background/iris\n", FRAME_W, FRAME_H);
        last_info_ms = now_ms;
    }

    const char *state_str = "L";
    if (state == 1) state_str = "T";
    else if (state == 2) state_str = "B";

#if DEBUG_VERBOSE
    Serial.printf("E,%lu,%d,%d,%.2f,%s,dir=%s,dsp=%lums,cls=%lums\n",
                  (unsigned long)now_ms, x, y, conf, state_str, dir_to_name(dir),
                  (unsigned long)dsp_ms, (unsigned long)cls_ms);
#else
    (void)dir;
    (void)dsp_ms;
    (void)cls_ms;
    Serial.printf("E,%lu,%d,%d,%.2f,%s\n",
                  (unsigned long)now_ms, x, y, conf, state_str);
#endif
#else
    (void)now_ms;
    (void)x;
    (void)y;
    (void)conf;
    (void)state;
    (void)dir;
    (void)dsp_ms;
    (void)cls_ms;
#endif
}
#endif

void setup()
{
#if ENABLE_IMAGE_PREVIEW
    Serial.setTxBufferSize(4096);
#endif
    Serial.begin(SERIAL_BAUD);
    delay(500);

#if !ENABLE_IMAGE_PREVIEW
    Serial.println("ESP32-S3-N16R8 + OV3660 + Edge Impulse FOMO Eye Tracker (sub-cell + no-drift)");
    Serial.printf("Heap free: %lu | PSRAM total: %lu | PSRAM free: %lu\n",
                  (unsigned long)ESP.getFreeHeap(),
                  (unsigned long)ESP.getPsramSize(),
                  (unsigned long)ESP.getFreePsram());
    Serial.printf("I,eye-tracker,1,%d,%d,background/iris\n", FRAME_W, FRAME_H);
    last_info_ms = millis();
#endif

    if (init_camera() != ESP_OK) {
        while (true) {
            delay(1000);
        }
    }

#if ENABLE_IMAGE_PREVIEW
    tx_buf[0].pixels = (uint8_t *)ps_malloc(FRAME_W * FRAME_H);
    tx_buf[1].pixels = (uint8_t *)ps_malloc(FRAME_W * FRAME_H);
    tx_queue = xQueueCreate(2, sizeof(int));
    tx_slot_free[0] = xSemaphoreCreateBinary();
    tx_slot_free[1] = xSemaphoreCreateBinary();
    xSemaphoreGive(tx_slot_free[0]);
    xSemaphoreGive(tx_slot_free[1]);
    xTaskCreatePinnedToCore(preview_tx_task, "preview_tx", 8192, nullptr, 1, nullptr, 0);
#endif
}

void loop()
{
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
#if !ENABLE_IMAGE_PREVIEW
        Serial.println("WARN: esp_camera_fb_get failed");
#endif
        delay(10);
        return;
    }

    frame_to_model_image(fb);
#if ENABLE_IMAGE_PREVIEW
    xSemaphoreTake(tx_slot_free[tx_write_idx], portMAX_DELAY);
    frame_to_preview_image(fb, tx_buf[tx_write_idx].pixels);
#endif
    esp_camera_fb_return(fb);

    uint32_t dsp_ms = 0;
    uint32_t cls_ms = 0;

#if ENABLE_IMAGE_PREVIEW && !PREVIEW_RUN_INFERENCE
    (void)dsp_ms;
    (void)cls_ms;
    enqueue_preview_frame(0, 0, 0.0f, 0, 0, nullptr);
#else
    float det_x = 0.0f;
    float det_y = 0.0f;
    float det_conf = 0.0f;
    uint8_t heatmap_144[144];
    bool ok = run_fomo_subcell(&det_x, &det_y, &det_conf, heatmap_144, &dsp_ms, &cls_ms);

    tracker.update(ok, det_x, det_y, det_conf);

    int x = (int)(tracker.x + 0.5f);
    int y = (int)(tracker.y + 0.5f);
    float conf = tracker.conf;
    int state = tracker.state_id(); // 1=T, 2=B (blink hold), 0=L

    if (state == 1) {
        last_dir = classify_direction(x, y, state);
    } else if (state == 0) {
        last_dir = 0;
    }
    // state == 2 ('B'): giu nguyen last_dir qua luc chop mat

#if ENABLE_IMAGE_PREVIEW
    enqueue_preview_frame(x, y, conf, state, last_dir, heatmap_144);
#else
    uint32_t now_ms = millis();
    send_serial_frame(now_ms, x, y, conf, state, last_dir, dsp_ms, cls_ms);
#endif
#endif
}
