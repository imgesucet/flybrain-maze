// fly_classify_cam -- XIAO ESP32-S3 Sense: stream a colour feature over USB serial AND WiFi.
//
// The camera captures a small RGB frame; for each sufficiently colourful pixel we bin its HUE
// into a 12-bin histogram. The normalised histogram (12 numbers) is the feature vector the
// mushroom-body classifier on the laptop learns and reads. One line per frame:
//
//     FV,<b0>,<b1>,...,<b11>\n        each b in 0..1000 (histogram * 1000, integer)
//
// Sent two ways, so the camera can run tethered OR wirelessly on the dog with a power bank:
//   * USB serial at 115200 (for flashing/debugging on the bench)
//   * WiFi: the XIAO is its OWN access point "FlyCam" (no router needed). Join that network,
//     then open a TCP socket to 192.168.4.1:3333 and read the FV lines. Host reader:
//     flybrain_edge.xiao.TcpCameraStream (fly-classify --camera-wifi).
//
// Board: Seeed XIAO ESP32-S3 (Sense).  FQBN esp32:esp32:XIAO_ESP32S3:PSRAM=opi.

#include "esp_camera.h"
#include <WiFi.h>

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
#define SAT_MIN 40     // ignore washed-out (low-saturation) pixels
#define VAL_MIN 40     // ignore near-black pixels

// --- WiFi access point: the camera makes its own network, no router needed -------------------
const char *AP_SSID = "FlyCam";
const char *AP_PASS = "flybrain";  // >= 8 chars; join this network from the laptop
const uint16_t TCP_PORT = 3333;
WiFiServer server(TCP_PORT);
WiFiClient client;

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

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  server.begin();
  server.setNoDelay(true);
  Serial.printf("READY fly_classify_cam: USB + WiFi AP '%s' pass '%s' -> tcp://%s:%u\n",
                AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str(), TCP_PORT);
}

void loop() {
  // accept a (new) TCP client if we do not have a live one
  if (!client || !client.connected()) {
    WiFiClient c = server.available();
    if (c) client = c;
  }

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) { Serial.println("ERR no frame"); delay(100); return; }

  uint32_t hist[N_BINS] = {0};
  uint32_t total = 0;
  for (size_t i = 0; i + 1 < fb->len; i += 2) {
    uint16_t px = (fb->buf[i] << 8) | fb->buf[i + 1];
    uint8_t r = ((px >> 11) & 0x1F) << 3;
    uint8_t g = ((px >> 5) & 0x3F) << 2;
    uint8_t b = (px & 0x1F) << 3;
    int h, s, v;
    rgb_to_hsv(r, g, b, h, s, v);
    if (s < SAT_MIN || v < VAL_MIN) continue;  // skip gray/dark
    hist[(h * N_BINS) / 360]++;
    total++;
  }
  esp_camera_fb_return(fb);

  char line[96];
  int n = snprintf(line, sizeof(line), "FV");
  for (int i = 0; i < N_BINS; i++) {
    uint32_t val = total ? (hist[i] * 1000UL) / total : 0;
    n += snprintf(line + n, sizeof(line) - n, ",%lu", (unsigned long)val);
  }
  Serial.println(line);                                  // USB
  if (client && client.connected()) {                    // WiFi
    client.print(line);
    client.print('\n');
  }
  delay(100);  // ~10 Hz
}
