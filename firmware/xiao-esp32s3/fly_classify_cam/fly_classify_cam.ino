// fly_classify_cam -- XIAO ESP32-S3 Sense: stream a colour feature over USB serial AND BLE.
//
// The camera captures a small RGB frame; for each sufficiently colourful pixel we bin its HUE
// into a 12-bin histogram. The normalised histogram (12 numbers) is the feature vector the
// mushroom-body classifier on the laptop learns and reads. One line per frame:
//
//     FV,<b0>,<b1>,...,<b11>\n        each b in 0..1000 (histogram * 1000, integer)
//
// Sent two ways, so the camera can run tethered OR wirelessly on the dog with a power bank:
//   * USB serial at 115200 (for flashing/debugging on the bench)
//   * BLE, Nordic-UART style: device name "FlyCam", notifies the FV line on the TX
//     characteristic. Host reader: flybrain_edge.xiao.BleCameraStream (fly-classify --camera-ble).
//
// Board: Seeed XIAO ESP32-S3 (Sense).  FQBN esp32:esp32:XIAO_ESP32S3:PSRAM=opi.
// Needs ESP32 Arduino core 3.x (bundles BLEDevice.h). Core 4.0.0 removed it.

#include "esp_camera.h"
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// --- XIAO ESP32-S3 Sense camera pin map (OV2640) ---------------------------------------------
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  10
#define SIOD_GPIO_NUM  40
#define SIOC_GPIO_NUM  39
#define Y9_GPIO_NUM    48
#define Y8_GPIO_NUM    11
#define Y7_GPIO_NUM    12
#define Y6_GPIO_NUM    14
#define Y5_GPIO_NUM    16
#define Y4_GPIO_NUM    18
#define Y3_GPIO_NUM    17
#define Y2_GPIO_NUM    15
#define VSYNC_GPIO_NUM 38
#define HREF_GPIO_NUM  47
#define PCLK_GPIO_NUM  13

#define N_BINS 12
#define IMG_W 96       // FRAMESIZE_96X96 width, for the horizontal position
#define SAT_MIN 40     // ignore washed-out (low-saturation) pixels
#define VAL_MIN 40     // ignore near-black pixels
#define RED_LO 45      // "red" hue <= RED_LO (includes orange, for white-balance drift)
#define RED_HI 320     // or hue >= RED_HI (deep red / magenta)

// Nordic UART Service (NUS) UUIDs -- the same style the Bittle uses, recognised by BLE tools.
#define NUS_SERVICE "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define NUS_TX      "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  // device -> host, notify

static BLECharacteristic *txChar = nullptr;
static bool bleConnected = false;

class ServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override { bleConnected = true; }
  void onDisconnect(BLEServer *s) override {
    bleConnected = false;
    s->startAdvertising();  // let the host reconnect
  }
};

static void rgb_to_hsv(uint8_t r, uint8_t g, uint8_t b, int &h, int &s, int &v) {
  int mx = max(r, max(g, b)), mn = min(r, min(g, b));
  v = mx;
  int d = mx - mn;
  s = mx == 0 ? 0 : (d * 255) / mx;
  if (d == 0) { h = 0; return; }
  int hh;
  if (mx == r)      hh = (60 * (g - b)) / d;
  else if (mx == g) hh = 120 + (60 * (b - r)) / d;
  else              hh = 240 + (60 * (r - g)) / d;
  if (hh < 0) hh += 360;
  h = hh;  // 0..359
}

static void start_ble() {
  BLEDevice::init("FlyCam");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCB());
  BLEService *svc = server->createService(NUS_SERVICE);
  txChar = svc->createCharacteristic(NUS_TX, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());
  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(NUS_SERVICE);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}

void setup() {
  Serial.begin(115200);
  delay(300);

  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM; config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM; config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM; config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM; config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM; config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM; config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM; config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM; config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.frame_size = FRAMESIZE_96X96;     // small: fast, plenty for colour
  config.pixel_format = PIXFORMAT_RGB565;  // colour
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.fb_count = 2;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("ERR camera init 0x%x\n", err);
    return;
  }
  start_ble();
  Serial.println("READY fly_classify_cam 12-bin hue (USB + BLE 'FlyCam')");
}

void loop() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) { Serial.println("ERR no frame"); delay(100); return; }

  uint32_t hist[N_BINS] = {0};
  uint32_t total = 0;
  uint64_t sumCol = 0, sumRow = 0;              // (x,y) centroid of ALL salient pixels
  uint32_t redN = 0;                            // RED pixels specifically (hue < 30 or >= 330)
  uint64_t redCol = 0, redRow = 0;
  size_t npix = fb->len / 2;
  for (size_t i = 0; i + 1 < fb->len; i += 2) {
    uint16_t px = (fb->buf[i] << 8) | fb->buf[i + 1];
    uint8_t r = ((px >> 11) & 0x1F) << 3;
    uint8_t g = ((px >> 5) & 0x3F) << 2;
    uint8_t b = (px & 0x1F) << 3;
    int h, s, v;
    rgb_to_hsv(r, g, b, h, s, v);
    if (s < SAT_MIN || v < VAL_MIN) continue;  // skip gray/dark
    hist[(h * N_BINS) / 360]++;
    size_t p = i / 2;
    uint32_t col = p % IMG_W, row = p / IMG_W;
    sumCol += col; sumRow += row; total++;
    if (h <= RED_LO || h >= RED_HI) { redN++; redCol += col; redRow += row; }  // red/orange hue
  }
  esp_camera_fb_return(fb);

  // colour feature: FV,<b0..b11>
  char line[96];
  int n = snprintf(line, sizeof(line), "FV");
  for (int i = 0; i < N_BINS; i++) {
    uint32_t val = total ? (hist[i] * 1000UL) / total : 0;
    n += snprintf(line + n, sizeof(line) - n, ",%lu", (unsigned long)val);
  }
  Serial.println(line);
  if (bleConnected && txChar) { txChar->setValue((uint8_t *)line, n); txChar->notify(); }

  // position: POS,<x>,<y>,<cov>,<redx>,<redy>,<redcov>
  //   x,y: all-salient centroid; redx,redy: RED-only centroid. -1000..1000 (centre 0).
  //   x/redx: -1000 far LEFT .. +1000 far RIGHT. y/redy: -1000 TOP .. +1000 BOTTOM.
  //   cov/redcov: fraction of the frame (0..1000) that is salient / red.
  int imgH = npix / IMG_W;
  int x = total ? (int)(((long)(sumCol / total) * 2000) / (IMG_W - 1) - 1000) : 0;
  int y = (total && imgH > 1) ? (int)(((long)(sumRow / total) * 2000) / (imgH - 1) - 1000) : 0;
  int cov = npix ? (int)((total * 1000ULL) / npix) : 0;
  int rx = redN ? (int)(((long)(redCol / redN) * 2000) / (IMG_W - 1) - 1000) : 0;
  int ry = (redN && imgH > 1) ? (int)(((long)(redRow / redN) * 2000) / (imgH - 1) - 1000) : 0;
  int rcov = npix ? (int)((redN * 1000ULL) / npix) : 0;
  char pline[72];
  int m = snprintf(pline, sizeof(pline), "POS,%d,%d,%d,%d,%d,%d", x, y, cov, rx, ry, rcov);
  Serial.println(pline);
  if (bleConnected && txChar) { txChar->setValue((uint8_t *)pline, m); txChar->notify(); }

  delay(100);  // ~10 Hz
}
