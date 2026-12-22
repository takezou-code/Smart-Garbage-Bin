#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include "esp_camera.h"
#include "mbedtls/base64.h"
#include "driver/ledc.h"

// ============================================================================
// 1. CONFIGURATION (Wi-Fi, NVIDIA NIM API & Classification Prompt)
// ============================================================================
const char* WIFI_SSID     = "GSUNG 5574";
const char* WIFI_PASSWORD = "342;P2q8";

const char* NIM_API_URL   = "https://integrate.api.nvidia.com/v1/chat/completions";
// WARNING: this key is embedded in the sketch. If this file is ever shared or
// committed to a repository, rotate it in the NVIDIA NGC account immediately.
const char* NIM_API_KEY   = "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";
const char* NIM_MODEL     = "qwen/qwen4-35b-a3b";

// The model must ALWAYS judge under Taiwan's official waste sorting regulations
// and also identify WHAT the object is. Enforced reply format (one line):
//   CATEGORY|ENGLISH_NAME|中文名稱      e.g.  RECYCLE|BOTTLE|寶特瓶
const char* CLASSIFICATION_PROMPT =
  "You are a waste sorting inspector enforcing Taiwan's mandatory waste sorting "
  "regulations (環境部 resource recycling rules / 垃圾強制分類). "
  "Identify the main object in the photo, then judge it strictly under Taiwan "
  "recycling regulations: RECYCLE = 資源回收 (clean PET/HDPE bottles and containers, "
  "metal cans, glass, clean paper and cardboard, drink cartons) or TRASH = 一般垃圾 "
  "(dirty or oily paper containers, tissues, snack bags, composite/foil-laminated "
  "wrappers, food-stained items, ceramics, other non-recyclable general waste). "
  "Reply in EXACTLY one line with no extra text, format: "
  "CATEGORY|ENGLISH_NAME|中文名稱 "
  "CATEGORY is RECYCLE or TRASH. ENGLISH_NAME is ONE uppercase English word, max 8 "
  "letters (e.g. BOTTLE, CAN, PAPER, ACRYLIC, TISSUE). 中文名稱 is the object name in "
  "Traditional Chinese. Example: RECYCLE|BOTTLE|寶特瓶";

// ============================================================================
// 2. HARDWARE PIN DEFINITIONS (AI-Thinker ESP32-CAM)
// ============================================================================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// Dual Servo Hardware PWM Pins (Do NOT insert a MicroSD card when using IO13/IO14)
// Avoid IO12 (boot strapping pin), IO4 (flash LED), and IO2 (boot pin)
#define PIN_SERVO_TRASH   14  // General Trash lid servo signal (Orange/Yellow)
#define PIN_SERVO_RECYC   13  // Recycle lid servo signal (Orange/Yellow)

// Dedicated LEDC hardware PWM resources (isolated from camera XCLK on Timer 0 / Ch 0)
#define SERVO_LEDC_MODE      LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_TIMER     LEDC_TIMER_2
#define SERVO_LEDC_RES       LEDC_TIMER_14_BIT
#define SERVO_LEDC_MAX_DUTY  16384UL
#define SERVO_LEDC_FREQ_HZ   50UL
#define SERVO_CH_TRASH       LEDC_CHANNEL_4
#define SERVO_CH_RECYC       LEDC_CHANNEL_5

const int SERVO_MIN_US          = 600;   // 0 deg pulse width (safe against end-stop buzz)
const int SERVO_MAX_US          = 2400;  // 180 deg pulse width
const int SERVO_CLOSED_DEG      = 0;
const int SERVO_RAMP_STEP_DEG   = 3;     // Smooth ramp speed (3 deg per 20ms frame)
const bool SERVO_RELEASE_IDLE   = true;  // Set duty=0 when closed to prevent buzzing/heat

#define UNO_SERIAL        Serial
const uint32_t UART_BAUD  = 9600;

// UART protocol v3 (9600 8N1, LF-terminated lines)
//   Uno -> CAM : "SCAN" | "GETIP" | "DIAG" | "LOG:<msg>"
//                "CFG:<trashDeg>:<recycDeg>"
//                "ACT:<T|R|C>:<angle>:<holdMs>"
//   CAM -> Uno : "IP:<addr>" | "STEP:WIFI|SNAP|B64|API"
//                "RES:<CATEGORY>:<ITEM_EN>:<INFO>"
//                "SRV:DONE:<T|R|C>"
//                "DIAG:<CAM_OK|ERR>:<WIFI_OK|NO>:<IP>:<HEAP_KB>"
//                "LOG:<msg>"

// ============================================================================
// 3. GLOBAL STATE & DUAL-BOARD LOG RING BUFFER
// ============================================================================
WebServer server(80);

const int LOG_CAPACITY = 45;
String logRing[LOG_CAPACITY];
int logHead  = 0;
int logCount = 0;

uint8_t* lastPhotoBuf        = nullptr;
size_t   lastPhotoLen        = 0;
String   lastCategory        = "NONE";
String   lastItemEn          = "---";
String   lastItemZh          = "";
String   lastHttpInfo        = "-";
String   lastRawReply        = "No scan performed yet";
String   lastFullHttpBody    = "No HTTP response yet";
unsigned long lastDurationMs = 0;
unsigned long scanCounter    = 0;

bool camReady         = false;
bool servoReady       = false;
bool isScanning       = false;
bool isServoBusy      = false;
bool pendingWebScan   = false;
char pendingWebServo  = '\0'; // 'T' or 'R' when triggered from Web UI

int cfgTrashAngle     = 75;
int cfgRecycAngle     = 75;
int curTrashAngle     = SERVO_CLOSED_DEG;
int curRecycAngle     = SERVO_CLOSED_DEG;

// ============================================================================
// 4. LOGGING & UTILITY HELPERS
// ============================================================================
void appendLogRing(const String& source, const String& msg) {
  char ts[20];
  snprintf(ts, sizeof(ts), "[%7.2fs] ", millis() / 1000.0f);
  String entry = String(ts) + "[" + source + "] " + msg;

  logRing[logHead] = entry;
  logHead = (logHead + 1) % LOG_CAPACITY;
  if (logCount < LOG_CAPACITY) {
    logCount++;
  }
}

void logCam(const String& msg, bool forwardToUno = true) {
  appendLogRing("CAM", msg);
  if (forwardToUno) {
    // Keep forwarded lines <= 52 chars so Uno's 64-byte SoftwareSerial RX buffer never overflows
    String shortMsg = (msg.length() > 52) ? msg.substring(0, 52) : msg;
    UNO_SERIAL.print("LOG:");
    UNO_SERIAL.println(shortMsg);
    delay(15);
  }
}

String htmlEscape(const String& src) {
  String out;
  out.reserve(src.length() + 16);
  for (size_t i = 0; i < src.length(); i++) {
    char c = src[i];
    if (c == '&')      out += "&amp;";
    else if (c == '<') out += "&lt;";
    else if (c == '>') out += "&gt;";
    else if (c == '"') out += "&quot;";
    else               out += c;
  }
  return out;
}

String jsonEscape(const String& src) {
  String out;
  out.reserve(src.length() + 16);
  for (size_t i = 0; i < src.length(); i++) {
    char c = src[i];
    if (c == '"')       out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else if (c == '\t') out += "\\t";
    else if ((uint8_t)c >= 0x20) out += c;
  }
  return out;
}

// ============================================================================
// 5. HARDWARE 50Hz SERVO CONTROLLER (Native ESP-IDF LEDC, Core 2.x & 3.x Safe)
// ============================================================================
uint32_t angleToLedcDuty(int angle) {
  if (angle < 0) angle = 0;
  if (angle > 180) angle = 180;
  uint32_t pulseUs = (uint32_t)SERVO_MIN_US +
                     ((uint32_t)angle * (uint32_t)(SERVO_MAX_US - SERVO_MIN_US)) / 180UL;
  return (uint32_t)(((uint64_t)pulseUs * (uint64_t)SERVO_LEDC_MAX_DUTY) / 20000ULL);
}

void setServoRawDuty(ledc_channel_t ch, uint32_t duty) {
  if (!servoReady) return;
  ledc_set_duty(SERVO_LEDC_MODE, ch, duty);
  ledc_update_duty(SERVO_LEDC_MODE, ch);
}

void writeServoAngle(ledc_channel_t ch, int angle) {
  setServoRawDuty(ch, angleToLedcDuty(angle));
}

void releaseServoChannel(ledc_channel_t ch) {
  if (SERVO_RELEASE_IDLE) {
    setServoRawDuty(ch, 0);
  }
}

void servoWaitWithWeb(unsigned long waitMs) {
  unsigned long start = millis();
  while (millis() - start < waitMs) {
    server.handleClient();
    delay(10);
  }
}

void smoothMoveServo(ledc_channel_t ch, int& curDeg, int targetDeg) {
  if (targetDeg < 0) targetDeg = 0;
  if (targetDeg > 180) targetDeg = 180;

  if (curDeg == targetDeg) {
    writeServoAngle(ch, targetDeg);
    servoWaitWithWeb(200);
    return;
  }

  int step = (targetDeg > curDeg) ? SERVO_RAMP_STEP_DEG : -SERVO_RAMP_STEP_DEG;
  while (curDeg != targetDeg) {
    curDeg += step;
    if ((step > 0 && curDeg > targetDeg) || (step < 0 && curDeg < targetDeg)) {
      curDeg = targetDeg;
    }
    writeServoAngle(ch, curDeg);
    servoWaitWithWeb(20);
  }
}

bool initServos() {
  ledc_timer_config_t timerCfg = {};
  timerCfg.speed_mode      = SERVO_LEDC_MODE;
  timerCfg.duty_resolution = SERVO_LEDC_RES;
  timerCfg.timer_num       = SERVO_LEDC_TIMER;
  timerCfg.freq_hz         = SERVO_LEDC_FREQ_HZ;
  timerCfg.clk_cfg         = LEDC_AUTO_CLK;
  if (ledc_timer_config(&timerCfg) != ESP_OK) {
    return false;
  }

  ledc_channel_config_t trashCfg = {};
  trashCfg.gpio_num   = PIN_SERVO_TRASH;
  trashCfg.speed_mode = SERVO_LEDC_MODE;
  trashCfg.channel    = SERVO_CH_TRASH;
  trashCfg.intr_type  = LEDC_INTR_DISABLE;
  trashCfg.timer_sel  = SERVO_LEDC_TIMER;
  trashCfg.duty       = 0;
  trashCfg.hpoint     = 0;
  if (ledc_channel_config(&trashCfg) != ESP_OK) {
    return false;
  }

  ledc_channel_config_t recycCfg = {};
  recycCfg.gpio_num   = PIN_SERVO_RECYC;
  recycCfg.speed_mode = SERVO_LEDC_MODE;
  recycCfg.channel    = SERVO_CH_RECYC;
  recycCfg.intr_type  = LEDC_INTR_DISABLE;
  recycCfg.timer_sel  = SERVO_LEDC_TIMER;
  recycCfg.duty       = 0;
  recycCfg.hpoint     = 0;
  if (ledc_channel_config(&recycCfg) != ESP_OK) {
    return false;
  }

  servoReady = true;

  // Home one servo at a time at boot to avoid simultaneous inrush current spikes
  writeServoAngle(SERVO_CH_TRASH, SERVO_CLOSED_DEG);
  delay(350);
  releaseServoChannel(SERVO_CH_TRASH);
  curTrashAngle = SERVO_CLOSED_DEG;

  writeServoAngle(SERVO_CH_RECYC, SERVO_CLOSED_DEG);
  delay(350);
  releaseServoChannel(SERVO_CH_RECYC);
  curRecycAngle = SERVO_CLOSED_DEG;

  return true;
}

void runServoCycle(char lid, int openAngle, unsigned long holdMs) {
  if (!servoReady) {
    logCam("ERR: Servo LEDC not initialized");
    return;
  }

  if (openAngle < 0) openAngle = 0;
  if (openAngle > 150) openAngle = 150;
  if (holdMs > 10000UL) holdMs = 10000UL;

  isServoBusy = true;

  if (lid == 'C') {
    logCam("Servo home both -> 0 deg", false);
    smoothMoveServo(SERVO_CH_TRASH, curTrashAngle, SERVO_CLOSED_DEG);
    servoWaitWithWeb(250);
    releaseServoChannel(SERVO_CH_TRASH);

    smoothMoveServo(SERVO_CH_RECYC, curRecycAngle, SERVO_CLOSED_DEG);
    servoWaitWithWeb(250);
    releaseServoChannel(SERVO_CH_RECYC);
  } else if (lid == 'T' || lid == 'R') {
    bool isTrash        = (lid == 'T');
    ledc_channel_t ch   = isTrash ? SERVO_CH_TRASH : SERVO_CH_RECYC;
    int& curDeg         = isTrash ? curTrashAngle : curRecycAngle;
    String name         = isTrash ? "TRASH(IO14)" : "RECYC(IO13)";

    logCam("Servo " + name + " -> " + String(openAngle) + "d (" + String(holdMs) + "ms)", false);
    smoothMoveServo(ch, curDeg, openAngle);
    servoWaitWithWeb(holdMs);
    smoothMoveServo(ch, curDeg, SERVO_CLOSED_DEG);
    servoWaitWithWeb(300);
    releaseServoChannel(ch);
  }

  isServoBusy = false;
}

// ============================================================================
// 6. CAMERA & WI-FI SUBSYSTEM
// ============================================================================
bool initCamera() {
  camera_config_t config = {};
  config.ledc_channel  = LEDC_CHANNEL_0;
  config.ledc_timer    = LEDC_TIMER_0;
  config.pin_d0        = Y2_GPIO_NUM;
  config.pin_d1        = Y3_GPIO_NUM;
  config.pin_d2        = Y4_GPIO_NUM;
  config.pin_d3        = Y5_GPIO_NUM;
  config.pin_d4        = Y6_GPIO_NUM;
  config.pin_d5        = Y7_GPIO_NUM;
  config.pin_d6        = Y8_GPIO_NUM;
  config.pin_d7        = Y9_GPIO_NUM;
  config.pin_xclk      = XCLK_GPIO_NUM;
  config.pin_pclk      = PCLK_GPIO_NUM;
  config.pin_vsync     = VSYNC_GPIO_NUM;
  config.pin_href      = HREF_GPIO_NUM;
  config.pin_sscb_sda  = SIOD_GPIO_NUM;
  config.pin_sscb_scl  = SIOC_GPIO_NUM;
  config.pin_pwdn      = PWDN_GPIO_NUM;
  config.pin_reset     = RESET_GPIO_NUM;
  config.sccb_i2c_port = 0;
  config.xclk_freq_hz  = 20000000;
  config.pixel_format  = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size   = FRAMESIZE_QVGA; // 320x240
    config.jpeg_quality = 12;
    config.fb_count     = 2;
    config.fb_location  = CAMERA_FB_IN_PSRAM;
    config.grab_mode    = CAMERA_GRAB_LATEST;
  } else {
    config.frame_size   = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count     = 1;
    config.fb_location  = CAMERA_FB_IN_DRAM;
    config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
  }

  return (esp_camera_init(&config) == ESP_OK);
}

bool initCameraWithRetry() {
  for (int attempt = 1; attempt <= 2; attempt++) {
    if (initCamera()) {
      return true;
    }
    logCam("Cam init attempt " + String(attempt) + " failed, power-cycling...");
    esp_camera_deinit();
    pinMode(PWDN_GPIO_NUM, OUTPUT);
    digitalWrite(PWDN_GPIO_NUM, HIGH);
    delay(150);
    digitalWrite(PWDN_GPIO_NUM, LOW);
    delay(150);
  }
  return false;
}

bool captureAndCachePhoto() {
  if (!camReady) return false;

  camera_fb_t* stale = esp_camera_fb_get();
  if (stale) {
    esp_camera_fb_return(stale);
  }

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    return false;
  }

  if (lastPhotoBuf != nullptr) {
    free(lastPhotoBuf);
    lastPhotoBuf = nullptr;
    lastPhotoLen = 0;
  }

  lastPhotoBuf = (uint8_t*)(psramFound() ? ps_malloc(fb->len) : malloc(fb->len));
  if (!lastPhotoBuf) {
    esp_camera_fb_return(fb);
    return false;
  }

  memcpy(lastPhotoBuf, fb->buf, fb->len);
  lastPhotoLen = fb->len;
  esp_camera_fb_return(fb);
  return true;
}

void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  logCam("Connecting WiFi: " + String(WIFI_SSID));
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    delay(250);
  }

  if (WiFi.status() == WL_CONNECTED) {
    logCam("WiFi OK IP=" + WiFi.localIP().toString() + " RSSI=" + String(WiFi.RSSI()) + "dBm");
  } else {
    logCam("WiFi FAILED status=" + String(WiFi.status()));
  }
}

void sendIpToUno() {
  if (WiFi.status() == WL_CONNECTED) {
    UNO_SERIAL.print("IP:");
    UNO_SERIAL.println(WiFi.localIP().toString());
  } else {
    UNO_SERIAL.println("IP:NO_WIFI");
  }
}

// ============================================================================
// 7. NVIDIA NIM VISION CLASSIFICATION PIPELINE
// ============================================================================
String extractAssistantContent(const String& json) {
  int msgIdx = json.indexOf("\"message\"");
  int searchStart = (msgIdx >= 0) ? msgIdx : 0;

  int keyIdx = json.indexOf("\"content\":", searchStart);
  if (keyIdx < 0) {
    return json.substring(0, min((size_t)240, (size_t)json.length()));
  }

  int pos = keyIdx + 10;
  while (pos < (int)json.length() && (json[pos] == ' ' || json[pos] == '\t')) {
    pos++;
  }
  if (pos >= (int)json.length() || json[pos] != '"') {
    return json.substring(pos, min((int)json.length(), pos + 180));
  }

  pos++;
  String content;
  content.reserve(128);
  bool escaped = false;
  while (pos < (int)json.length()) {
    char c = json[pos++];
    if (escaped) {
      if (c == 'n' || c == 't') content += ' ';
      else content += c;
      escaped = false;
    } else if (c == '\\') {
      escaped = true;
    } else if (c == '"') {
      break;
    } else {
      content += c;
    }
  }
  content.trim();
  return content;
}

String sanitizeLabel(String s) {
  s.trim();
  s.toUpperCase();
  String clean;
  for (unsigned int i = 0; i < s.length() && clean.length() < 8; i++) {
    char c = s[i];
    bool ok = (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == ' ' || c == '-';
    if (ok && !(c == ' ' && clean.length() == 0)) clean += c;
  }
  while (clean.length() > 0 && clean[clean.length() - 1] == ' ') {
    clean = clean.substring(0, clean.length() - 1);
  }
  return clean;
}

bool parseAiReply(const String& reply, String& category, String& itemEn, String& itemZh) {
  String r = reply;
  r.trim();

  int p1 = r.indexOf('|');
  if (p1 > 0) {
    int p2 = r.indexOf('|', p1 + 1);
    String cat = r.substring(0, p1);
    cat.trim();
    cat.toUpperCase();
    if (cat == "RECYCLE" || cat == "TRASH") {
      category = cat;
      itemEn   = (p2 > p1) ? r.substring(p1 + 1, p2) : "";
      itemZh   = (p2 > p1) ? r.substring(p2 + 1) : "";
      itemEn.trim();
      itemZh.trim();
      String clean = sanitizeLabel(itemEn);
      itemEn = (clean.length() > 0) ? clean : "OBJECT";
      return true;
    }
  }

  String up = r;
  up.toUpperCase();
  if (up.startsWith("RECYCLE"))      category = "RECYCLE";
  else if (up.startsWith("TRASH"))   category = "TRASH";
  else if (r.indexOf("一般垃圾") >= 0) category = "TRASH";
  else if (r.indexOf("不可回收") >= 0 || r.indexOf("無法回收") >= 0) category = "TRASH";
  else if (r.indexOf("回收") >= 0)   category = "RECYCLE";
  else return false;

  itemEn = "OBJECT";
  itemZh = "";
  int colon = r.indexOf(':');
  if (colon >= 0) {
    String clean = sanitizeLabel(r.substring(colon + 1));
    if (clean.length() > 0) itemEn = clean;
  }
  return true;
}

String runNimClassification() {
  isScanning = true;
  unsigned long tStart = millis();
  scanCounter++;
  logCam("=== Scan #" + String(scanCounter) + " started ===");

  if (!camReady) {
    camReady = initCameraWithRetry();
    if (!camReady) {
      lastCategory = "ERR";
      lastHttpInfo = "CAM_INIT";
      lastRawReply = "Camera hardware not initialized (check ribbon cable & 5V power)";
      lastDurationMs = millis() - tStart;
      logCam("Abort: CAM_INIT");
      isScanning = false;
      return "RES:ERR::CAM_INIT";
    }
    logCam("Camera init OK");
  }

  // Step 1: Wi-Fi check
  UNO_SERIAL.println("STEP:WIFI");
  connectWiFi();
  if (WiFi.status() != WL_CONNECTED) {
    lastCategory = "ERR";
    lastHttpInfo = "NO_WIFI";
    lastRawReply = "WiFi disconnected";
    lastDurationMs = millis() - tStart;
    logCam("Abort: NO_WIFI");
    isScanning = false;
    return "RES:ERR::WIFI";
  }

  // Step 2: Snap photo
  UNO_SERIAL.println("STEP:SNAP");
  if (!captureAndCachePhoto()) {
    lastCategory = "ERR";
    lastHttpInfo = "CAM_FAIL";
    lastRawReply = "Camera capture or malloc failed";
    lastDurationMs = millis() - tStart;
    logCam("Abort: CAM_FAIL");
    isScanning = false;
    return "RES:ERR::CAM";
  }
  logCam("Captured JPEG: " + String(lastPhotoLen) + " bytes");

  // Step 3: Base64 encode
  UNO_SERIAL.println("STEP:B64");
  size_t b64Required = 0;
  mbedtls_base64_encode(nullptr, 0, &b64Required, lastPhotoBuf, lastPhotoLen);

  unsigned char* b64Buf = (unsigned char*)(psramFound() ? ps_malloc(b64Required + 1) : malloc(b64Required + 1));
  if (!b64Buf) {
    lastCategory = "ERR";
    lastHttpInfo = "MEM_ERR";
    lastRawReply = "Base64 buffer malloc failed";
    lastDurationMs = millis() - tStart;
    logCam("Abort: MEM_ERR");
    isScanning = false;
    return "RES:ERR::MEM";
  }

  size_t b64OutLen = 0;
  int encRet = mbedtls_base64_encode(b64Buf, b64Required + 1, &b64OutLen, lastPhotoBuf, lastPhotoLen);
  if (encRet != 0) {
    free(b64Buf);
    lastCategory = "ERR";
    lastHttpInfo = "B64_ERR";
    lastRawReply = "Base64 encode error: " + String(encRet);
    lastDurationMs = millis() - tStart;
    logCam("Abort: B64_ERR");
    isScanning = false;
    return "RES:ERR::B64";
  }
  b64Buf[b64OutLen] = '\0';

  String payload;
  payload.reserve(b64OutLen + 1400);
  payload += "{\"model\":\"";
  payload += NIM_MODEL;
  payload += "\",\"messages\":[{\"role\":\"user\",\"content\":[{\"type\":\"text\",\"text\":\"";
  payload += CLASSIFICATION_PROMPT;
  payload += "\"},{\"type\":\"image_url\",\"image_url\":{\"url\":\"data:image/jpeg;base64,";
  payload += (const char*)b64Buf;
  payload += "\"}}]}],\"max_tokens\":80,\"temperature\":0.1,\"stream\":false,\"chat_template_kwargs\":{\"enable_thinking\":false}}";

  free(b64Buf);

  // Step 4: Call NVIDIA NIM HTTPS API
  UNO_SERIAL.println("STEP:API");
  logCam("POST NIM (" + String(payload.length()) + " B)");

  WiFiClientSecure secureClient;
  secureClient.setInsecure();
  secureClient.setTimeout(25);

  HTTPClient http;
  if (!http.begin(secureClient, NIM_API_URL)) {
    lastCategory = "ERR";
    lastHttpInfo = "BEGIN_ERR";
    lastRawReply = "HTTPS begin failed";
    lastDurationMs = millis() - tStart;
    logCam("Abort: HTTPS begin failed");
    isScanning = false;
    return "RES:ERR::CONN";
  }

  http.setTimeout(25000);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Accept", "application/json");
  http.addHeader("Authorization", String("Bearer ") + NIM_API_KEY);

  unsigned long tApi = millis();
  int httpCode = http.POST(payload);
  unsigned long apiMs = millis() - tApi;
  String resultLine;

  if (httpCode > 0) {
    String response = http.getString();
    lastFullHttpBody = response;
    lastHttpInfo = String(httpCode);

    if (httpCode == 200) {
      String content = extractAssistantContent(response);
      lastRawReply = content;
      String itemEn, itemZh;
      if (parseAiReply(content, lastCategory, itemEn, itemZh)) {
        lastItemEn = itemEn;
        lastItemZh = itemZh;
      } else {
        lastCategory = "UNKNOWN";
        lastItemEn   = "---";
        lastItemZh   = "";
      }
      resultLine = "RES:" + lastCategory + ":" + lastItemEn + ":200";
      logCam("HTTP 200 (" + String(apiMs) + "ms) -> " + lastCategory + " " + lastItemEn);
      logCam("Reply: " + content, false);
    } else {
      lastRawReply = response.substring(0, min((size_t)300, (size_t)response.length()));
      lastCategory = "ERR";
      lastItemEn   = "---";
      lastItemZh   = "";
      resultLine = "RES:ERR::HTTP" + String(httpCode);
      logCam("HTTP ERR " + String(httpCode) + " (" + String(apiMs) + "ms)");
    }
  } else {
    lastHttpInfo = String(httpCode);
    lastRawReply = "HTTP Error: " + http.errorToString(httpCode);
    lastFullHttpBody = lastRawReply;
    lastCategory = "ERR";
    lastItemEn   = "---";
    lastItemZh   = "";
    resultLine = "RES:ERR::NET";
    logCam("NET ERR: " + http.errorToString(httpCode));
  }

  http.end();
  lastDurationMs = millis() - tStart;
  logCam("Total time: " + String(lastDurationMs) + "ms");
  isScanning = false;
  return resultLine;
}

// ============================================================================
// 8. WEB DEBUG CONSOLE, LIVE PREVIEW & REMOTE SERVO TEST ENDPOINTS
// ============================================================================
void handleLogs() {
  String out;
  out.reserve(logCount * 72);
  if (logCount == 0) {
    out = "No logs yet.";
  } else {
    int startIdx = (logHead - logCount + LOG_CAPACITY) % LOG_CAPACITY;
    for (int i = 0; i < logCount; i++) {
      int idx = (startIdx + i) % LOG_CAPACITY;
      out += logRing[idx] + "\n";
    }
  }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain; charset=utf-8", out);
}

void handleStatus() {
  String json;
  json.reserve(512);
  json += "{\"category\":\"" + jsonEscape(lastCategory) + "\"";
  json += ",\"itemEn\":\"" + jsonEscape(lastItemEn) + "\"";
  json += ",\"itemZh\":\"" + jsonEscape(lastItemZh) + "\"";
  json += ",\"http\":\"" + jsonEscape(lastHttpInfo) + "\"";
  json += ",\"scanCount\":" + String(scanCounter);
  json += ",\"photoLen\":" + String(lastPhotoLen);
  json += ",\"durationMs\":" + String(lastDurationMs);
  json += ",\"freeHeap\":" + String(ESP.getFreeHeap());
  json += ",\"camReady\":" + String(camReady ? "true" : "false");
  json += ",\"servoReady\":" + String(servoReady ? "true" : "false");
  json += ",\"scanning\":" + String((isScanning || pendingWebScan) ? "true" : "false");
  json += ",\"rawReply\":\"" + jsonEscape(lastRawReply) + "\"}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8", json);
}

void handleRaw() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8", lastFullHttpBody);
}

void handleLastJpg() {
  if (!lastPhotoBuf || lastPhotoLen == 0) {
    server.send(404, "text/plain", "No photo captured yet");
    return;
  }
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(lastPhotoLen);
  server.send(200, "image/jpeg", "");
  WiFiClient client = server.client();
  client.write(lastPhotoBuf, lastPhotoLen);
}

void handleLiveJpg() {
  if (!camReady) {
    server.sendHeader("Cache-Control", "no-store");
    server.send(503, "text/plain", "Camera not initialized");
    return;
  }
  if (isScanning || pendingWebScan) {
    server.sendHeader("Cache-Control", "no-store");
    server.send(503, "text/plain", "Busy scanning");
    return;
  }

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    server.send(500, "text/plain", "Camera capture failed");
    return;
  }
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.sendHeader("Connection", "close");
  server.setContentLength(fb->len);
  server.send(200, "image/jpeg", "");
  WiFiClient client = server.client();
  client.write(fb->buf, fb->len);
  esp_camera_fb_return(fb);
}

void handleTrigger() {
  if (isScanning || pendingWebScan || isServoBusy) {
    server.send(409, "application/json", "{\"status\":\"busy\"}");
    return;
  }
  pendingWebScan = true;
  logCam("Web /trigger queued");
  server.sendHeader("Cache-Control", "no-store");
  server.send(202, "application/json", "{\"status\":\"queued\"}");
}

void handleServoTest() {
  if (isScanning || isServoBusy || pendingWebServo != '\0') {
    server.send(409, "application/json", "{\"status\":\"busy\"}");
    return;
  }
  String lid = server.arg("lid");
  lid.toUpperCase();
  if (lid == "T" || lid == "R") {
    pendingWebServo = lid[0];
    logCam("Web servo test queued: " + lid);
    server.sendHeader("Cache-Control", "no-store");
    server.send(202, "application/json", "{\"status\":\"queued\"}");
  } else {
    server.send(400, "application/json", "{\"error\":\"use lid=T or lid=R\"}");
  }
}

void handleRoot() {
  String html;
  html.reserve(6200);
  html += "<!DOCTYPE html><html lang='zh-Hant'><head><meta charset='utf-8'>";
  html += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  html += "<title>Smart Bin Dual-Log Debug</title>";
  html += "<style>";
  html += "body{font-family:system-ui,sans-serif;max-width:820px;margin:16px auto;padding:0 12px;background:#f5f7fa;color:#222;}";
  html += ".card{background:#fff;border-radius:10px;padding:14px;margin-bottom:14px;box-shadow:0 2px 6px rgba(0,0,0,.08);}";
  html += ".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:14px;}";
  html += "img{width:100%;border-radius:8px;border:1px solid #ddd;display:block;margin:8px 0;background:#111;min-height:180px;object-fit:contain;}";
  html += ".badge{display:inline-block;padding:4px 10px;border-radius:6px;font-weight:bold;background:#e3f2fd;color:#0d47a1;}";
  html += ".badge.RECYCLE{background:#e8f5e9;color:#1b5e20;}";
  html += ".badge.TRASH{background:#fff3e0;color:#e65100;}";
  html += ".badge.ERR,.badge.UNKNOWN{background:#ffebee;color:#b71c1c;}";
  html += "pre{background:#161b22;color:#e6edf3;padding:10px;border-radius:6px;white-space:pre-wrap;word-break:break-all;font-size:13px;line-height:1.45;}";
  html += "#liveLog{max-height:280px;overflow-y:auto;}";
  html += ".btn{display:inline-block;padding:8px 14px;background:#1976d2;color:#fff;text-decoration:none;border:none;border-radius:6px;margin-right:8px;margin-bottom:6px;cursor:pointer;font-size:14px;}";
  html += ".btn:disabled{opacity:.5;cursor:not-allowed;}";
  html += ".meta{font-size:13px;color:#555;}";
  html += "</style></head><body>";

  html += "<h2>Smart Bin Dual-Board Debug Console</h2>";
  html += "<div class='card'>";
  html += "<button id='btnScan' class='btn' style='background:#2e7d32;' onclick='triggerScan()'>Trigger AI Scan</button>";
  html += "<button id='btnStream' class='btn' onclick='toggleStream()'>Pause Live View</button>";
  html += "<button class='btn' style='background:#ef6c00;' onclick=\"testSrv('T')\">Test Trash (IO14)</button>";
  html += "<button class='btn' style='background:#00897b;' onclick=\"testSrv('R')\">Test Recyc (IO13)</button>";
  html += "<a class='btn' href='/raw' target='_blank' style='background:#546e7a;'>Raw NIM JSON</a>";
  html += "<p>Model: <b>" + String(NIM_MODEL) + "</b> | Cam: <b id='sCam'>" + String(camReady ? "OK" : "ERR") + "</b> | Servo PWM: <b id='sSrv'>" + String(servoReady ? "OK" : "ERR") + "</b> | Heap: <b id='sHeap'>" + String(ESP.getFreeHeap()) + "</b> B</p>";
  html += "<p>Result: <span id='sCat' class='badge " + htmlEscape(lastCategory) + "'>" + htmlEscape(lastCategory) + "</span>";
  html += " &nbsp; Item: <b id='sItemEn'>" + htmlEscape(lastItemEn) + "</b> <span id='sItemZh' style='color:#555;'>" + htmlEscape(lastItemZh) + "</span>";
  html += " &nbsp; HTTP: <b id='sHttp'>" + htmlEscape(lastHttpInfo) + "</b></p>";
  html += "<p>Scan #<b id='sCnt'>" + String(scanCounter) + "</b> | Image: <b id='sLen'>" + String(lastPhotoLen) + "</b> B | Duration: <b id='sDur'>" + String(lastDurationMs) + "</b> ms</p>";
  html += "<p><b>AI Parsed Reply:</b></p><pre id='sReply'>" + htmlEscape(lastRawReply) + "</pre>";
  html += "</div>";

  html += "<div class='grid'>";
  html += "<div class='card'><h3>1. Live Camera Preview</h3>";
  html += "<div class='meta' id='fpsInfo'>Connecting live preview...</div>";
  html += "<img id='liveImg' alt='Live Preview'></div>";

  html += "<div class='card'><h3>2. Last Photo Sent to AI</h3>";
  html += "<div class='meta' id='lastMeta'>" + String(lastPhotoLen > 0 ? "Synced with AI scan" : "No photo captured yet") + "</div>";
  html += "<img id='lastImg' src='" + String(lastPhotoLen > 0 ? ("/last.jpg?t=" + String(millis())) : "") + "' alt='Last Sent Photo'></div>";
  html += "</div>";

  html += "<div class='card'><h3>Live Dual-Board Log ([CAM] + [UNO])</h3>";
  html += "<pre id='liveLog'>Loading logs...</pre></div>";

  html += "<script>";
  html += "let streamActive=true, lastSeenScan=" + String(scanCounter) + ", frameTimes=[], liveTimer=null;";
  html += "const liveImg=document.getElementById('liveImg'), fpsInfo=document.getElementById('fpsInfo');";

  html += "function scheduleNextFrame(ms){clearTimeout(liveTimer);if(streamActive)liveTimer=setTimeout(loadLiveFrame,ms);}";
  html += "function loadLiveFrame(){if(!streamActive)return;liveImg.src='/live.jpg?t='+Date.now();}";
  html += "liveImg.onload=()=>{const now=performance.now();frameTimes.push(now);frameTimes=frameTimes.filter(t=>now-t<2000);";
  html += "const fps=(frameTimes.length/2).toFixed(1);fpsInfo.textContent='Streaming (~'+fps+' FPS)';scheduleNextFrame(250);};";
  html += "liveImg.onerror=()=>{fpsInfo.textContent='Paused (Camera error or AI scanning...)';scheduleNextFrame(1000);};";

  html += "function toggleStream(){streamActive=!streamActive;document.getElementById('btnStream').textContent=streamActive?'Pause Live View':'Resume Live View';";
  html += "if(streamActive){fpsInfo.textContent='Resuming...';loadLiveFrame();}else{clearTimeout(liveTimer);fpsInfo.textContent='Paused by user';}}";

  html += "async function triggerScan(){const b=document.getElementById('btnScan');b.disabled=true;b.textContent='Scanning...';";
  html += "try{await fetch('/trigger');}catch(e){} setTimeout(()=>{b.disabled=false;b.textContent='Trigger AI Scan';},1500);}";

  html += "async function testSrv(lid){try{await fetch('/servo?lid='+lid);}catch(e){}}";

  html += "async function pollState(){try{";
  html += "const [lr,sr]=await Promise.all([fetch('/logs'),fetch('/status')]);";
  html += "const logTxt=await lr.text();const el=document.getElementById('liveLog');";
  html += "const atBot=el.scrollTop+el.clientHeight>=el.scrollHeight-20;el.textContent=logTxt;if(atBot)el.scrollTop=el.scrollHeight;";
  html += "const st=await sr.json();";
  html += "document.getElementById('sCam').textContent=st.camReady?'OK':'ERR';";
  html += "document.getElementById('sSrv').textContent=st.servoReady?'OK':'ERR';";
  html += "const catEl=document.getElementById('sCat');catEl.textContent=st.category;catEl.className='badge '+st.category;";
  html += "document.getElementById('sItemEn').textContent=st.itemEn;";
  html += "document.getElementById('sItemZh').textContent=st.itemZh;";
  html += "document.getElementById('sHttp').textContent=st.http;";
  html += "document.getElementById('sCnt').textContent=st.scanCount;";
  html += "document.getElementById('sLen').textContent=st.photoLen;";
  html += "document.getElementById('sDur').textContent=st.durationMs;";
  html += "document.getElementById('sHeap').textContent=st.freeHeap;";
  html += "document.getElementById('sReply').textContent=st.rawReply;";
  html += "if(st.scanCount!==lastSeenScan && st.photoLen>0){lastSeenScan=st.scanCount;";
  html += "document.getElementById('lastImg').src='/last.jpg?t='+Date.now();";
  html += "document.getElementById('lastMeta').textContent='Updated at Scan #'+st.scanCount;}";
  html += "}catch(e){}}";

  html += "loadLiveFrame();pollState();setInterval(pollState,1500);";
  html += "</script></body></html>";

  server.send(200, "text/html; charset=utf-8", html);
}

// ============================================================================
// 9. UART COMMAND DISPATCHER, SETUP & MAIN LOOP
// ============================================================================
void handleActCommand(const String& cmd) {
  // Format: ACT:<T|R|C>:<angle>:<holdMs>
  if (cmd.length() < 5) return;
  char lid = cmd[4];
  int p1 = cmd.indexOf(':', 4);
  int p2 = (p1 > 0) ? cmd.indexOf(':', p1 + 1) : -1;

  int angle = (lid == 'R') ? cfgRecycAngle : cfgTrashAngle;
  unsigned long holdMs = 1500;
  if (p1 > 0 && p2 > p1) {
    angle  = cmd.substring(p1 + 1, p2).toInt();
    holdMs = (unsigned long)cmd.substring(p2 + 1).toInt();
  } else if (p1 > 0) {
    angle  = cmd.substring(p1 + 1).toInt();
  }

  runServoCycle(lid, angle, holdMs);
  UNO_SERIAL.print("SRV:DONE:");
  UNO_SERIAL.println(lid);
}

void handleCfgCommand(const String& cmd) {
  // Format: CFG:<trashDeg>:<recycDeg>
  int colon = cmd.indexOf(':', 4);
  if (colon > 4) {
    int t = cmd.substring(4, colon).toInt();
    int r = cmd.substring(colon + 1).toInt();
    if (t >= 20 && t <= 130) cfgTrashAngle = t;
    if (r >= 20 && r <= 130) cfgRecycAngle = r;
    logCam("Synced angles T=" + String(cfgTrashAngle) + " R=" + String(cfgRecycAngle), false);
  }
}

void setup() {
  UNO_SERIAL.begin(UART_BAUD);
  UNO_SERIAL.setTimeout(50);
  delay(350);
  UNO_SERIAL.println(); // Flush clean newline after 115200-baud ROM bootloader output

  logCam("Booting ESP32-CAM v3 (PSRAM=" + String(psramFound() ? "YES" : "NO") + ")");

  // 1. Init camera first (uses LEDC Timer 0 / Channel 0)
  camReady = initCameraWithRetry();
  if (camReady) {
    logCam("Camera init OK");
  } else {
    logCam("FATAL: Camera init failed (check ribbon/5V)");
    UNO_SERIAL.println("RES:ERR::CAM_INIT");
  }

  // 2. Init dual hardware PWM servos on isolated LEDC Timer 2 / Channel 4 & 5
  if (initServos()) {
    logCam("Servo HW-PWM OK (T=IO14 R=IO13)");
  } else {
    logCam("ERR: Servo LEDC init failed");
  }

  // 3. Bring up Wi-Fi & Web Debug Console
  connectWiFi();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/logs", HTTP_GET, handleLogs);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/raw", HTTP_GET, handleRaw);
  server.on("/last.jpg", HTTP_GET, handleLastJpg);
  server.on("/live.jpg", HTTP_GET, handleLiveJpg);
  server.on("/trigger", HTTP_GET, handleTrigger);
  server.on("/servo", HTTP_GET, handleServoTest);
  server.begin();
  logCam("HTTP server started on port 80");

  sendIpToUno();
}

void loop() {
  server.handleClient();

  if (pendingWebScan) {
    pendingWebScan = false;
    String res = runNimClassification();
    UNO_SERIAL.println(res);
  }

  if (pendingWebServo != '\0') {
    char lid = pendingWebServo;
    pendingWebServo = '\0';
    int ang = (lid == 'R') ? cfgRecycAngle : cfgTrashAngle;
    runServoCycle(lid, ang, 1500);
  }

  if (UNO_SERIAL.available() > 0) {
    String cmd = UNO_SERIAL.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() == 0) return;

    if (cmd == "SCAN") {
      logCam("RX cmd: SCAN", false);
      String res = runNimClassification();
      UNO_SERIAL.println(res);
    } else if (cmd == "GETIP") {
      logCam("RX cmd: GETIP", false);
      if (WiFi.status() != WL_CONNECTED) {
        UNO_SERIAL.println("IP:WIFI RETRY..");
      }
      connectWiFi();
      sendIpToUno();
      if (!camReady) {
        logCam("WARN: Camera not ready (CAM_INIT)");
      }
    } else if (cmd == "DIAG") {
      logCam("RX cmd: DIAG", false);
      String diagLine = "DIAG:";
      diagLine += (camReady ? "OK:" : "ERR:");
      diagLine += (WiFi.status() == WL_CONNECTED ? "OK:" : "NO:");
      diagLine += (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : "NO_WIFI");
      diagLine += ":";
      diagLine += String(ESP.getFreeHeap() / 1024);
      UNO_SERIAL.println(diagLine);
    } else if (cmd.startsWith("ACT:")) {
      handleActCommand(cmd);
    } else if (cmd.startsWith("CFG:")) {
      handleCfgCommand(cmd);
    } else if (cmd.startsWith("LOG:")) {
      appendLogRing("UNO", cmd.substring(4));
    }
  }
} 