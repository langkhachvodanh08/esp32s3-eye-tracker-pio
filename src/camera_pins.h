#ifndef CAMERA_PINS_H
#define CAMERA_PINS_H

// Cau hinh chan camera cho board ESP32-S3-N16R8 + OV3660 / OV2640
// Theo chuan CAMERA_MODEL_ESP32S3_EYE (pho bien nhat cho ESP32-S3-WROOM-1 N16R8 CAM,
// vi du: Freenove ESP32-S3-WROOM CAM va cac board clone N16R8 CAM).
//
// LUU Y: Neu camera init that bai, hay doi chieu lai so chan in tren PCB/schematic
// cua dung nha san xuat board ban dang cam.
// Ngoai ra tren N16R8 (Octal PSRAM), GPIO 35, 36, 37 duoc dung noi bo cho PSRAM.

#define CAMERA_PIN_PWDN   -1
#define CAMERA_PIN_RESET  -1
#define CAMERA_PIN_XCLK   15
#define CAMERA_PIN_SIOD    4
#define CAMERA_PIN_SIOC    5

#define CAMERA_PIN_D7     16  // Y9
#define CAMERA_PIN_D6     17  // Y8
#define CAMERA_PIN_D5     18  // Y7
#define CAMERA_PIN_D4     12  // Y6
#define CAMERA_PIN_D3     10  // Y5
#define CAMERA_PIN_D2      8  // Y4
#define CAMERA_PIN_D1      9  // Y3
#define CAMERA_PIN_D0     11  // Y2

#define CAMERA_PIN_VSYNC   6
#define CAMERA_PIN_HREF    7
#define CAMERA_PIN_PCLK   13

#endif // CAMERA_PINS_H
