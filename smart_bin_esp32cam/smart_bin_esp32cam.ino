#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include "esp_camera.h"
#include "mbedtls/base64.h"
#include "driver/ledc.h"
#include <Preferences.h>
#include <vector>
#include "web_ui.h"

// ============================================================================
// 1. CONFIGURATION (Wi-Fi, Default AI Provider & Classification Prompt)
// ============================================================================
const char* WIFI_SSID     = "GSUNG 5574";
const char* WIFI_PASSWORD = "342;P2q8";

// Factory defaults (used only until you save a provider in the Web UI -> NVS)
const char* DEFAULT_AI_PRESET = "nvidia";
const char* DEFAULT_AI_MODE   = "openai"; // "openai" or "gemini"
const char* NIM_API_URL       = "https://integrate.api.nvidia.com/v1";
// WARNING: this key is embedded in the sketch. If this file is ever shared or
// committed to a repository, rotate it in the NVIDIA NGC account immediately.
const char* NIM_API_KEY       = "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";
const char* NIM_MODEL         = "qwen/qwen4-35b-a3b";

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
bool isProbing        = false;
bool isServoBusy      = false;
bool pendingWebScan   = false;
char pendingWebServo  = '\0'; // 'T' or 'R' when triggered from Web UI

int cfgTrashAngle     = 75;
int cfgRecycAngle     = 75;
int curTrashAngle     = SERVO_CLOSED_DEG;
int curRecycAngle     = SERVO_CLOSED_DEG;

struct AiConfig {
  String preset;          // "nvidia", "openrouter", "gemini", "openai_api", "groq", "custom"
  String mode;            // "openai" (Chat Completions) or "gemini" (Native generateContent)
  String baseUrl;         // e.g. https://openrouter.ai/api/v1 or https://generativelanguage.googleapis.com/v1beta
  String apiKey;          // Stored persistently in NVS; masked in Web UI
  String model;           // Active model ID
  bool   disableThinking; // Append chat_template_kwargs.enable_thinking=false (NVIDIA/Qwen only)
  int    maxTokens;       // Max output tokens (64..2048)
};

Preferences prefs;
AiConfig aiCfg;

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
// 5. MULTI-PROVIDER CONFIG PERSISTENCE (ESP32 NVS Flash)
// ============================================================================
String normalizeBaseUrl(String url, const String& mode) {
  url.trim();
  while (url.endsWith("/")) {
    url.remove(url.length() - 1);
  }
  if (mode == "openai" && url.endsWith("/chat/completions")) {
    url.remove(url.length() - 17);
  }
  if (url.endsWith("/models")) {
    url.remove(url.length() - 7);
  }
  while (url.endsWith("/")) {
    url.remove(url.length() - 1);
  }
  return url;
}

String extractUrlOrigin(const String& url) {
  String low = url;
  low.trim();
  low.toLowerCase();
  int schemeEnd = low.indexOf("://");
  if (schemeEnd < 0) return "";
  int pathStart = low.indexOf('/', schemeEnd + 3);
  return (pathStart > 0) ? low.substring(0, pathStart) : low;
}

String maskApiKey(const String& key) {
  if (key.length() == 0) return "(none)";
  if (key.length() <= 10) return "****";
  return key.substring(0, 6) + "..." + key.substring(key.length() - 4);
}

String stripGeminiModelPrefix(String model) {
  model.trim();
  if (model.startsWith("models/")) {
    model.remove(0, 7);
  }
  return model;
}

bool containsAnyToken(const String& lower, const char* const* tokens, size_t count) {
  for (size_t i = 0; i < count; i++) {
    if (lower.indexOf(tokens[i]) >= 0) return true;
  }
  return false;
}

bool isLikelyVisionModel(const String& id, bool isGeminiMode) {
  String low = id;
  low.toLowerCase();

  if (isGeminiMode) {
    const char* const nonVis[] = {
      "embedding", "embed", "tts", "imagen", "veo", "aqa",
      "robotics", "native-audio", "live", "whisper", "transcribe"
    };
    if (containsAnyToken(low, nonVis, sizeof(nonVis) / sizeof(nonVis[0]))) {
      return false;
    }
    return (low.indexOf("gemini") >= 0 || low.indexOf("gemma-3") >= 0 || low.indexOf("gemma-4") >= 0);
  }

  const char* const exclude[] = {
    "embed", "rerank", "whisper", "tts", "audio", "moderation", "guard", "safety"
  };
  if (containsAnyToken(low, exclude, sizeof(exclude) / sizeof(exclude[0]))) {
    return false;
  }

  const char* const visHints[] = {
    "-vl", "_vl", "vl-", "vision", "gemini", "gemma-3", "gemma-4",
    "gpt-4o", "gpt-4.1", "gpt-5", "claude", "llava", "pixtral",
    "internvl", "molmo", "omni", "multimodal", "qwen4", "scout",
    "maverick", "minicpm-v", "phi-4-multimodal", "neva", "vila", "cosmos"
  };
  return containsAnyToken(low, visHints, sizeof(visHints) / sizeof(visHints[0]));
}

String providerLabel() {
  if (aiCfg.mode == "gemini") return "Gemini Native";
  if (aiCfg.baseUrl.indexOf("openrouter.ai") >= 0) return "OpenRouter";
  if (aiCfg.baseUrl.indexOf("nvidia.com") >= 0)    return "NVIDIA NIM";
  if (aiCfg.baseUrl.indexOf("openai.com") >= 0)    return "OpenAI";
  if (aiCfg.baseUrl.indexOf("groq.com") >= 0)      return "Groq";
  return "OpenAI-Compat";
}

void setDefaultAiConfig() {
  aiCfg.preset          = DEFAULT_AI_PRESET;
  aiCfg.mode            = DEFAULT_AI_MODE;
  aiCfg.baseUrl         = normalizeBaseUrl(String(NIM_API_URL), aiCfg.mode);
  aiCfg.apiKey          = String(NIM_API_KEY);
  aiCfg.model           = String(NIM_MODEL);
  aiCfg.disableThinking = true;
  aiCfg.maxTokens       = 256;
}

void loadAiConfig() {
  setDefaultAiConfig();
  if (!prefs.begin("ai_cfg", false)) {
    logCam("WARN: NVS open failed, using defaults", false);
    return;
  }
  aiCfg.preset          = prefs.getString("preset", aiCfg.preset);
  aiCfg.mode            = prefs.getString("mode", aiCfg.mode);
  if (aiCfg.mode != "gemini" && aiCfg.mode != "openai") aiCfg.mode = "openai";
  aiCfg.baseUrl         = normalizeBaseUrl(prefs.getString("baseUrl", aiCfg.baseUrl), aiCfg.mode);
  aiCfg.apiKey          = prefs.getString("apiKey", aiCfg.apiKey);
  aiCfg.model           = prefs.getString("model", aiCfg.model);
  aiCfg.disableThinking = prefs.getBool("noThink", aiCfg.disableThinking);
  aiCfg.maxTokens       = constrain(prefs.getInt("maxTok", aiCfg.maxTokens), 64, 2048);
  prefs.end();

  logCam("AI cfg: " + providerLabel() + " / " + aiCfg.model, false);
}

bool saveAiConfig() {
  if (!prefs.begin("ai_cfg", false)) {
    return false;
  }
  prefs.putString("preset", aiCfg.preset);
  prefs.putString("mode", aiCfg.mode);
  prefs.putString("baseUrl", aiCfg.baseUrl);
  prefs.putString("apiKey", aiCfg.apiKey);
  prefs.putString("model", aiCfg.model);
  prefs.putBool("noThink", aiCfg.disableThinking);
  prefs.putInt("maxTok", aiCfg.maxTokens);
  prefs.end();
  return true;
}

void resetAiConfig() {
  setDefaultAiConfig();
  if (prefs.begin("ai_cfg", false)) {
    prefs.clear();
    prefs.end();
  }
}

bool beginHttpClient(HTTPClient& http, WiFiClient& plainClient, WiFiClientSecure& secureClient,
                     const String& url, uint32_t timeoutMs) {
  uint32_t timeoutSec = (timeoutMs + 999UL) / 1000UL;
  if (url.startsWith("https://")) {
    // NOTE: setInsecure() skips TLS certificate validation for multi-provider prototyping.
    secureClient.setInsecure();
    secureClient.setTimeout(timeoutSec);
    if (!http.begin(secureClient, url)) return false;
  } else {
    plainClient.setTimeout(timeoutSec);
    if (!http.begin(plainClient, url)) return false;
  }
  http.setTimeout(timeoutMs);
  return true;
}

// ============================================================================
// 6. HARDWARE PWM SERVO DRIVER (Isolated LEDC Timer 2 / Channel 4 & 5)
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
    bool isTrash      = (lid == 'T');
    ledc_channel_t ch = isTrash ? SERVO_CH_TRASH : SERVO_CH_RECYC;
    int& curDeg       = isTrash ? curTrashAngle : curRecycAngle;
    String name       = isTrash ? "TRASH(IO14)" : "RECYC(IO13)";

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
// 7. CAMERA & WI-FI SUBSYSTEM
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
// 8. MULTI-PROVIDER VISION CLASSIFICATION & STREAMING MODEL DISCOVERY
// ============================================================================
String readJsonStringAt(const String& json, int quotePos, int& nextPos) {
  String out;
  if (quotePos < 0 || quotePos >= (int)json.length() || json[quotePos] != '"') {
    nextPos = quotePos;
    return out;
  }
  int pos = quotePos + 1;
  int len = (int)json.length();
  while (pos < len) {
    char c = json[pos++];
    if (c == '\\' && pos < len) {
      char esc = json[pos++];
      if (esc == 'n' || esc == 't' || esc == 'r') {
        out += ' ';
      } else if (esc == 'u' && pos + 4 <= len) {
        uint32_t cp = 0;
        bool hexOk = true;
        for (int k = 0; k < 4; k++) {
          char h = json[pos + k];
          cp <<= 4;
          if (h >= '0' && h <= '9')      cp |= (uint32_t)(h - '0');
          else if (h >= 'a' && h <= 'f') cp |= (uint32_t)(h - 'a' + 10);
          else if (h >= 'A' && h <= 'F') cp |= (uint32_t)(h - 'A' + 10);
          else { hexOk = false; break; }
        }
        if (hexOk) {
          pos += 4;
          if (cp < 0x80) {
            out += (char)cp;
          } else if (cp < 0x800) {
            out += (char)(0xC0 | (cp >> 6));
            out += (char)(0x80 | (cp & 0x3F));
          } else {
            out += (char)(0xE0 | (cp >> 12));
            out += (char)(0x80 | ((cp >> 6) & 0x3F));
            out += (char)(0x80 | (cp & 0x3F));
          }
        } else {
          out += esc;
        }
      } else {
        out += esc;
      }
    } else if (c == '"') {
      break;
    } else {
      out += c;
    }
  }
  nextPos = pos;
  return out;
}

int skipJsonValue(const String& json, int pos) {
  int len = (int)json.length();
  while (pos < len && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n')) {
    pos++;
  }
  if (pos >= len) return len;

  if (json[pos] == '"') {
    int nextPos = pos;
    readJsonStringAt(json, pos, nextPos);
    return nextPos;
  }
  if (json[pos] == '{' || json[pos] == '[') {
    int depth = 0;
    while (pos < len) {
      char c = json[pos];
      if (c == '"') {
        int nextPos = pos;
        readJsonStringAt(json, pos, nextPos);
        pos = nextPos;
        continue;
      }
      if (c == '{' || c == '[') depth++;
      else if (c == '}' || c == ']') {
        depth--;
        if (depth <= 0) return pos + 1;
      }
      pos++;
    }
    return len;
  }
  while (pos < len && json[pos] != ',' && json[pos] != '}' && json[pos] != ']') {
    pos++;
  }
  return pos;
}

String extractAssistantContent(const String& json) {
  int msgIdx = json.indexOf("\"message\"");
  int searchStart = (msgIdx >= 0) ? msgIdx : 0;

  int keyIdx = json.indexOf("\"content\":", searchStart);
  if (keyIdx < 0) {
    int cut = (json.length() < 240) ? (int)json.length() : 240;
    return json.substring(0, cut);
  }

  int pos = keyIdx + 10;
  while (pos < (int)json.length() && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\n' || json[pos] == '\r')) {
    pos++;
  }
  if (pos >= (int)json.length() || json[pos] != '"') {
    int endPos = pos + 180;
    if (endPos > (int)json.length()) endPos = (int)json.length();
    return json.substring(pos, endPos);
  }

  int nextPos = pos;
  String content = readJsonStringAt(json, pos, nextPos);
  content.trim();
  return content;
}

// Extract the last non-thought text part from Gemini generateContent JSON
String extractGeminiContent(const String& json) {
  int candIdx = json.indexOf("\"candidates\"");
  if (candIdx < 0) {
    int cut = (json.length() < 240) ? (int)json.length() : 240;
    return json.substring(0, cut);
  }
  int partsIdx = json.indexOf("\"parts\"", candIdx);
  if (partsIdx < 0) {
    int endPos = candIdx + 240;
    if (endPos > (int)json.length()) endPos = (int)json.length();
    return json.substring(candIdx, endPos);
  }
  int pos = json.indexOf('[', partsIdx);
  if (pos < 0) return "";
  pos++;

  int len = (int)json.length();
  String bestText;

  while (pos < len) {
    while (pos < len && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n' || json[pos] == ',')) {
      pos++;
    }
    if (pos >= len || json[pos] == ']') break;
    if (json[pos] != '{') {
      pos = skipJsonValue(json, pos);
      continue;
    }
    pos++;

    bool isThought = false;
    String partText;

    while (pos < len) {
      while (pos < len && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n' || json[pos] == ',')) {
        pos++;
      }
      if (pos >= len) break;
      if (json[pos] == '}') {
        pos++;
        break;
      }
      if (json[pos] != '"') {
        pos++;
        continue;
      }
      int nextPos = pos;
      String key = readJsonStringAt(json, pos, nextPos);
      pos = nextPos;
      while (pos < len && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n')) pos++;
      if (pos < len && json[pos] == ':') pos++;
      while (pos < len && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n')) pos++;

      if (key == "thought") {
        if (json.startsWith("true", pos)) {
          isThought = true;
        }
        pos = skipJsonValue(json, pos);
      } else if (key == "text" && pos < len && json[pos] == '"') {
        partText = readJsonStringAt(json, pos, nextPos);
        pos = nextPos;
      } else {
        pos = skipJsonValue(json, pos);
      }
    }

    partText.trim();
    if (!isThought && partText.length() > 0) {
      bestText = partText;
    }
  }

  if (bestText.length() == 0) {
    int cut = (json.length() < 240) ? (int)json.length() : 240;
    return json.substring(0, cut);
  }
  return bestText;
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

// Low-RAM streaming parser for OpenAI-compatible (/models) & Gemini (/v1beta/models)
struct ProbedModel {
  String id;
  bool   vis;
};

class ModelListParserStream : public Stream {
public:
  static const size_t  MAX_MODELS = 200;
  static const uint8_t MAX_STACK  = 24;
  static const uint8_t KEY_LEN    = 32;
  static const uint8_t STR_LEN    = 96;

  std::vector<ProbedModel> models;
  int  totalSeen = 0;
  bool truncated = false;

  explicit ModelListParserStream(bool geminiMode) : _geminiMode(geminiMode) {
    models.reserve(48);
    _curKey[0] = '\0';
    _strBuf[0] = '\0';
    resetCurrentModel();
  }

  int available() override { return 0; }
  int read() override      { return -1; }
  int peek() override      { return -1; }
  void flush() override    {}

  size_t write(uint8_t b) override {
    processChar((char)b);
    return 1;
  }

  size_t write(const uint8_t* buffer, size_t size) override {
    for (size_t i = 0; i < size; i++) {
      processChar((char)buffer[i]);
    }
    return size;
  }

private:
  enum Tag : uint8_t {
    TAG_NONE = 0,
    TAG_DATA_ARR,
    TAG_MODEL_OBJ,
    TAG_ARCH_OBJ,
    TAG_MODALITY_ARR,
    TAG_METHODS_ARR,
    TAG_OTHER
  };

  bool     _geminiMode;
  uint8_t  _stackTag[MAX_STACK];
  bool     _stackArr[MAX_STACK];
  uint8_t  _stackDepth    = 0;
  uint16_t _overflowDepth = 0;

  bool     _inString      = false;
  bool     _escaped       = false;
  bool     _readingKey    = false;
  bool     _readingVal    = false;
  bool     _expectVal     = false;

  char     _curKey[KEY_LEN];
  char     _strBuf[STR_LEN];
  uint8_t  _strLen        = 0;

  char     _curId[STR_LEN];
  bool     _curHasImage    = false;
  bool     _curSupportsGen = false;

  uint8_t currentTag() const {
    if (_overflowDepth > 0) return TAG_OTHER;
    return (_stackDepth > 0) ? _stackTag[_stackDepth - 1] : TAG_NONE;
  }

  bool inArray() const {
    return (_overflowDepth == 0 && _stackDepth > 0 && _stackArr[_stackDepth - 1]);
  }

  bool inObject() const {
    return (_overflowDepth == 0 && _stackDepth > 0 && !_stackArr[_stackDepth - 1]);
  }

  void pushTag(uint8_t tag, bool isArr) {
    if (_stackDepth < MAX_STACK && _overflowDepth == 0) {
      _stackTag[_stackDepth] = tag;
      _stackArr[_stackDepth] = isArr;
      _stackDepth++;
    } else {
      _overflowDepth++;
    }
  }

  void popTag() {
    if (_overflowDepth > 0) {
      _overflowDepth--;
    } else if (_stackDepth > 0) {
      _stackDepth--;
    }
  }

  void resetCurrentModel() {
    _curId[0]       = '\0';
    _curHasImage    = false;
    _curSupportsGen = false;
  }

  void flushCurrentModel() {
    if (_curId[0] == '\0') return;
    if (_geminiMode && !_curSupportsGen) return;

    String id(_curId);
    id.trim();
    if (id.length() == 0) return;

    bool vis = _curHasImage || isLikelyVisionModel(id, _geminiMode);
    totalSeen++;

    if (models.size() < MAX_MODELS) {
      models.push_back({id, vis});
    } else {
      truncated = true;
      if (vis) {
        // Keep vision-capable models if catalog exceeds MAX_MODELS
        for (size_t i = 0; i < models.size(); i++) {
          if (!models[i].vis) {
            models[i] = {id, vis};
            break;
          }
        }
      }
    }
  }

  void onStringValue() {
    uint8_t top = currentTag();
    if (top == TAG_MODEL_OBJ) {
      if (!_geminiMode && strcmp(_curKey, "id") == 0) {
        strncpy(_curId, _strBuf, STR_LEN - 1);
        _curId[STR_LEN - 1] = '\0';
      } else if (_geminiMode && strcmp(_curKey, "name") == 0) {
        const char* src = (strncmp(_strBuf, "models/", 7) == 0) ? (_strBuf + 7) : _strBuf;
        strncpy(_curId, src, STR_LEN - 1);
        _curId[STR_LEN - 1] = '\0';
      }
    } else if (top == TAG_ARCH_OBJ) {
      if (!_geminiMode && strcmp(_curKey, "modality") == 0) {
        const char* arrow = strstr(_strBuf, "->");
        const char* img   = strstr(_strBuf, "image");
        if (img != nullptr && (arrow == nullptr || img < arrow)) {
          _curHasImage = true;
        }
      }
    } else if (top == TAG_MODALITY_ARR) {
      if (strcmp(_strBuf, "image") == 0) {
        _curHasImage = true;
      }
    } else if (top == TAG_METHODS_ARR) {
      if (strcmp(_strBuf, "generateContent") == 0) {
        _curSupportsGen = true;
      }
    }
  }

  void processChar(char c) {
    if (_inString) {
      if (_escaped) {
        if ((_readingKey || _readingVal) && _strLen < STR_LEN - 1) {
          _strBuf[_strLen++] = c;
        }
        _escaped = false;
      } else if (c == '\\') {
        _escaped = true;
      } else if (c == '"') {
        _strBuf[_strLen] = '\0';
        if (_readingKey) {
          strncpy(_curKey, _strBuf, KEY_LEN - 1);
          _curKey[KEY_LEN - 1] = '\0';
          _readingKey = false;
        } else if (_readingVal) {
          onStringValue();
          _readingVal = false;
        }
        _inString = false;
      } else {
        if ((_readingKey || _readingVal) && _strLen < STR_LEN - 1) {
          _strBuf[_strLen++] = c;
        }
      }
      return;
    }

    if (c == ' ' || c == '\t' || c == '\r' || c == '\n') return;

    if (c == '"') {
      _inString = true;
      _escaped  = false;
      _strLen   = 0;
      if (inObject() && !_expectVal) {
        _readingKey = true;
      } else if (_expectVal || inArray()) {
        _readingVal = true;
        _expectVal  = false;
      }
    } else if (c == ':') {
      _expectVal = true;
    } else if (c == ',') {
      _expectVal = false;
      _curKey[0] = '\0';
    } else if (c == '{') {
      uint8_t parent = currentTag();
      uint8_t nextTag = TAG_OTHER;
      if (_stackDepth == 0 && _overflowDepth == 0) {
        nextTag = TAG_NONE;
      } else if (parent == TAG_DATA_ARR) {
        nextTag = TAG_MODEL_OBJ;
        resetCurrentModel();
      } else if (parent == TAG_MODEL_OBJ && strcmp(_curKey, "architecture") == 0) {
        nextTag = TAG_ARCH_OBJ;
      }
      pushTag(nextTag, false);
      _curKey[0] = '\0';
      _expectVal = false;
    } else if (c == '[') {
      uint8_t parent = currentTag();
      uint8_t nextTag = TAG_OTHER;
      if (_stackDepth == 0 && _overflowDepth == 0) {
        nextTag = TAG_DATA_ARR;
      } else if (parent == TAG_NONE && (strcmp(_curKey, "data") == 0 || strcmp(_curKey, "models") == 0)) {
        nextTag = TAG_DATA_ARR;
      } else if ((parent == TAG_ARCH_OBJ || parent == TAG_MODEL_OBJ) &&
                 strcmp(_curKey, "input_modalities") == 0) {
        nextTag = TAG_MODALITY_ARR;
      } else if (parent == TAG_MODEL_OBJ &&
                 strcmp(_curKey, "supportedGenerationMethods") == 0) {
        nextTag = TAG_METHODS_ARR;
      }
      pushTag(nextTag, true);
      _curKey[0] = '\0';
      _expectVal = false;
    } else if (c == '}') {
      if (_overflowDepth == 0 && _stackDepth > 0 && _stackTag[_stackDepth - 1] == TAG_MODEL_OBJ) {
        flushCurrentModel();
      }
      popTag();
      _curKey[0] = '\0';
      _expectVal = false;
    } else if (c == ']') {
      popTag();
      _curKey[0] = '\0';
      _expectVal = false;
    }
  }
};

String runAiClassification() {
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

  // Step 1: Wi-Fi & config check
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

  bool isGemini = (aiCfg.mode == "gemini");
  String baseUrl = normalizeBaseUrl(aiCfg.baseUrl, aiCfg.mode);
  if (!(baseUrl.startsWith("https://") || baseUrl.startsWith("http://")) || aiCfg.model.length() == 0) {
    lastCategory = "ERR";
    lastHttpInfo = "BAD_CFG";
    lastRawReply = "Invalid provider URL or empty model ID. Configure in Web UI.";
    lastDurationMs = millis() - tStart;
    logCam("Abort: BAD_CFG");
    isScanning = false;
    return "RES:ERR::BAD_CFG";
  }

  if ((isGemini || baseUrl.startsWith("https://")) && aiCfg.apiKey.length() == 0) {
    lastCategory = "ERR";
    lastHttpInfo = "NO_KEY";
    lastRawReply = "API Key is empty. Enter it in the Web UI AI Provider settings.";
    lastDurationMs = millis() - tStart;
    logCam("Abort: NO_KEY");
    isScanning = false;
    return "RES:ERR::NO_KEY";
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

  String endpoint;
  String payload;
  payload.reserve(b64OutLen + 1500);

  if (isGemini) {
    String slug = stripGeminiModelPrefix(aiCfg.model);
    endpoint = baseUrl + "/models/" + slug + ":generateContent";
    // Use at least 1024 output ceiling so thinking-enabled Gemini models never truncate
    int geminiMaxTok = (aiCfg.maxTokens < 1024) ? 1024 : aiCfg.maxTokens;
    payload += "{\"contents\":[{\"parts\":[{\"text\":\"";
    payload += jsonEscape(CLASSIFICATION_PROMPT);
    payload += "\"},{\"inlineData\":{\"mimeType\":\"image/jpeg\",\"data\":\"";
    payload += (const char*)b64Buf;
    payload += "\"}}]}],\"generationConfig\":{\"temperature\":0.1,\"maxOutputTokens\":";
    payload += String(geminiMaxTok);
    payload += "}}";
  } else {
    endpoint = baseUrl + "/chat/completions";
    payload += "{\"model\":\"";
    payload += jsonEscape(aiCfg.model);
    payload += "\",\"messages\":[{\"role\":\"user\",\"content\":[{\"type\":\"text\",\"text\":\"";
    payload += jsonEscape(CLASSIFICATION_PROMPT);
    payload += "\"},{\"type\":\"image_url\",\"image_url\":{\"url\":\"data:image/jpeg;base64,";
    payload += (const char*)b64Buf;
    payload += "\"}}]}],\"max_tokens\":";
    payload += String(aiCfg.maxTokens);
    payload += ",\"temperature\":0.1,\"stream\":false";
    if (aiCfg.disableThinking) {
      payload += ",\"chat_template_kwargs\":{\"enable_thinking\":false}";
    }
    payload += "}";
  }

  free(b64Buf);

  // Step 4: Call configured HTTPS / HTTP vision API
  UNO_SERIAL.println("STEP:API");
  logCam("POST " + String(isGemini ? "GEM " : "OAI ") + "(" + String(payload.length()) + " B)");

  WiFiClient plainClient;
  WiFiClientSecure secureClient;
  HTTPClient http;
  if (!beginHttpClient(http, plainClient, secureClient, endpoint, 25000)) {
    lastCategory = "ERR";
    lastHttpInfo = "BEGIN_ERR";
    lastRawReply = "HTTP begin failed: " + endpoint;
    lastDurationMs = millis() - tStart;
    logCam("Abort: HTTP begin failed");
    isScanning = false;
    return "RES:ERR::CONN";
  }

  http.addHeader("Content-Type", "application/json");
  http.addHeader("Accept", "application/json");
  if (isGemini) {
    http.addHeader("x-goog-api-key", aiCfg.apiKey);
  } else {
    if (aiCfg.apiKey.length() > 0) {
      http.addHeader("Authorization", String("Bearer ") + aiCfg.apiKey);
    }
    if (baseUrl.indexOf("openrouter.ai") >= 0) {
      http.addHeader("X-Title", "ESP32-SmartBin");
    }
  }

  unsigned long tApi = millis();
  int httpCode = http.POST(payload);
  unsigned long apiMs = millis() - tApi;
  String resultLine;

  if (httpCode > 0) {
    String response = http.getString();
    lastFullHttpBody = response;
    lastHttpInfo = String(httpCode);

    if (httpCode == 200) {
      String content = isGemini ? extractGeminiContent(response) : extractAssistantContent(response);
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
      int cut = (response.length() < 300) ? (int)response.length() : 300;
      lastRawReply = response.substring(0, cut);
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
// 9. WEB DEBUG CONSOLE, AI PROVIDER MANAGER & MODEL AUTO-PROBE ENDPOINTS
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
  json.reserve(640);
  json += "{\"category\":\"" + jsonEscape(lastCategory) + "\"";
  json += ",\"itemEn\":\"" + jsonEscape(lastItemEn) + "\"";
  json += ",\"itemZh\":\"" + jsonEscape(lastItemZh) + "\"";
  json += ",\"http\":\"" + jsonEscape(lastHttpInfo) + "\"";
  json += ",\"provider\":\"" + jsonEscape(providerLabel()) + "\"";
  json += ",\"mode\":\"" + jsonEscape(aiCfg.mode) + "\"";
  json += ",\"model\":\"" + jsonEscape(aiCfg.model) + "\"";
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

void handleAiConfig() {
  String json;
  json.reserve(384);
  json += "{\"preset\":\"" + jsonEscape(aiCfg.preset) + "\"";
  json += ",\"mode\":\"" + jsonEscape(aiCfg.mode) + "\"";
  json += ",\"baseUrl\":\"" + jsonEscape(aiCfg.baseUrl) + "\"";
  json += ",\"model\":\"" + jsonEscape(aiCfg.model) + "\"";
  json += ",\"provider\":\"" + jsonEscape(providerLabel()) + "\"";
  json += ",\"hasKey\":" + String(aiCfg.apiKey.length() > 0 ? "true" : "false");
  json += ",\"keyMask\":\"" + jsonEscape(maskApiKey(aiCfg.apiKey)) + "\"";
  json += ",\"disableThinking\":" + String(aiCfg.disableThinking ? "true" : "false");
  json += ",\"maxTokens\":" + String(aiCfg.maxTokens) + "}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8", json);
}

void handleAiSave() {
  String preset   = server.arg("preset");
  String mode     = server.arg("mode");
  String baseUrl  = server.arg("baseUrl");
  String model    = server.arg("model");
  String newKey   = server.arg("apiKey");
  String clearKey = server.arg("clearKey");
  String noThink  = server.arg("disableThinking");
  int    maxTok   = server.hasArg("maxTokens") ? server.arg("maxTokens").toInt() : 256;

  mode.trim();
  mode.toLowerCase();
  if (mode != "gemini" && mode != "openai") {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"Invalid mode\"}");
    return;
  }

  baseUrl = normalizeBaseUrl(baseUrl, mode);
  if (!(baseUrl.startsWith("https://") || baseUrl.startsWith("http://"))) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"Base URL must start with http:// or https://\"}");
    return;
  }

  model.trim();
  if (mode == "gemini") {
    model = stripGeminiModelPrefix(model);
  }
  if (model.length() == 0) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"Model ID cannot be empty\"}");
    return;
  }

  newKey.trim();
  String oldOrigin = extractUrlOrigin(aiCfg.baseUrl);
  String newOrigin = extractUrlOrigin(baseUrl);
  if (clearKey == "1") {
    aiCfg.apiKey = "";
  } else if (newKey.length() > 0) {
    aiCfg.apiKey = newKey;
  } else if (oldOrigin != newOrigin) {
    // Do not accidentally leak the previous provider's key to a different host
    aiCfg.apiKey = "";
  }

  aiCfg.preset          = (preset.length() > 0) ? preset : "custom";
  aiCfg.mode            = mode;
  aiCfg.baseUrl         = baseUrl;
  aiCfg.model           = model;
  aiCfg.disableThinking = (noThink == "1" || noThink == "true");
  aiCfg.maxTokens       = constrain(maxTok, 64, 2048);

  bool ok = saveAiConfig();
  logCam("AI saved: " + providerLabel() + " / " + aiCfg.model, false);

  String json = "{\"ok\":" + String(ok ? "true" : "false") +
                ",\"provider\":\"" + jsonEscape(providerLabel()) + "\"" +
                ",\"mode\":\"" + jsonEscape(aiCfg.mode) + "\"" +
                ",\"baseUrl\":\"" + jsonEscape(aiCfg.baseUrl) + "\"" +
                ",\"model\":\"" + jsonEscape(aiCfg.model) + "\"" +
                ",\"hasKey\":" + String(aiCfg.apiKey.length() > 0 ? "true" : "false") +
                ",\"keyMask\":\"" + jsonEscape(maskApiKey(aiCfg.apiKey)) + "\"}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(ok ? 200 : 500, "application/json; charset=utf-8", json);
}

void handleAiReset() {
  resetAiConfig();
  logCam("AI config reset to default", false);
  handleAiConfig();
}

void handleAiProbe() {
  if (isScanning || pendingWebScan || isServoBusy || isProbing) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"Device busy, try again in a moment\"}");
    return;
  }
  if (WiFi.status() != WL_CONNECTED) {
    server.send(503, "application/json", "{\"ok\":false,\"error\":\"WiFi not connected\"}");
    return;
  }

  String mode       = server.hasArg("mode") ? server.arg("mode") : aiCfg.mode;
  String baseUrl    = server.hasArg("baseUrl") ? server.arg("baseUrl") : aiCfg.baseUrl;
  String key        = server.arg("apiKey");
  bool   visionOnly = (server.arg("visionOnly") == "1");

  mode.trim();
  mode.toLowerCase();
  if (mode != "gemini" && mode != "openai") mode = "openai";

  baseUrl = normalizeBaseUrl(baseUrl, mode);
  if (!(baseUrl.startsWith("https://") || baseUrl.startsWith("http://"))) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"Base URL must start with http:// or https://\"}");
    return;
  }

  key.trim();
  if (key.length() == 0 && extractUrlOrigin(baseUrl) == extractUrlOrigin(aiCfg.baseUrl)) {
    key = aiCfg.apiKey;
  }

  bool isGemini = (mode == "gemini");
  String probeUrl;
  if (isGemini) {
    probeUrl = baseUrl + "/models?pageSize=200";
  } else {
    probeUrl = baseUrl + "/models";
    if (visionOnly && baseUrl.indexOf("openrouter.ai") >= 0) {
      probeUrl += "?input_modalities=image&output_modalities=text";
    }
  }

  isProbing = true;
  unsigned long t0 = millis();
  logCam("Probe " + String(isGemini ? "GEM " : "OAI ") + extractUrlOrigin(baseUrl), false);

  WiFiClient plainClient;
  WiFiClientSecure secureClient;
  HTTPClient http;
  if (!beginHttpClient(http, plainClient, secureClient, probeUrl, 15000)) {
    isProbing = false;
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"HTTP begin failed\"}");
    return;
  }

  http.addHeader("Accept", "application/json");
  http.addHeader("Accept-Encoding", "identity");
  if (isGemini) {
    if (key.length() > 0) http.addHeader("x-goog-api-key", key);
  } else {
    if (key.length() > 0) http.addHeader("Authorization", String("Bearer ") + key);
    if (baseUrl.indexOf("openrouter.ai") >= 0) {
      http.addHeader("X-Title", "ESP32-SmartBin");
    }
  }

  int httpCode = http.GET();
  String out;

  if (httpCode == 200) {
    ModelListParserStream parser(isGemini);
    int bytesRead = http.writeToStream(&parser);
    unsigned long elapsed = millis() - t0;

    out.reserve(parser.models.size() * 52 + 192);
    out += "{\"ok\":true,\"http\":200,\"ms\":";
    out += String(elapsed);
    out += ",\"bytes\":";
    out += String(bytesRead);
    out += ",\"total\":";
    out += String(parser.totalSeen);
    out += ",\"truncated\":";
    out += (parser.truncated ? "true" : "false");
    out += ",\"probeUrl\":\"";
    out += jsonEscape(probeUrl);
    out += "\",\"models\":[";
    for (size_t i = 0; i < parser.models.size(); i++) {
      if (i > 0) out += ",";
      out += "{\"id\":\"";
      out += jsonEscape(parser.models[i].id);
      out += "\",\"v\":";
      out += (parser.models[i].vis ? "1" : "0");
      out += "}";
    }
    out += "]}";

    logCam("Probe OK: " + String(parser.models.size()) + "/" + String(parser.totalSeen) +
           " models (" + String(elapsed) + "ms)", false);
  } else if (httpCode > 0) {
    String errBody = http.getString();
    if (errBody.length() > 260) errBody = errBody.substring(0, 260);
    out = "{\"ok\":false,\"http\":" + String(httpCode) +
          ",\"probeUrl\":\"" + jsonEscape(probeUrl) + "\"" +
          ",\"error\":\"" + jsonEscape(errBody) + "\"}";
    logCam("Probe HTTP " + String(httpCode), false);
  } else {
    out = "{\"ok\":false,\"http\":" + String(httpCode) +
          ",\"probeUrl\":\"" + jsonEscape(probeUrl) + "\"" +
          ",\"error\":\"" + jsonEscape(http.errorToString(httpCode)) + "\"}";
    logCam("Probe NET ERR: " + http.errorToString(httpCode), false);
  }

  http.end();
  isProbing = false;

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8", out);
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
  if (isScanning || pendingWebScan || isProbing) {
    server.sendHeader("Cache-Control", "no-store");
    server.send(503, "text/plain", "Busy scanning or probing");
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
  if (isScanning || pendingWebScan || isServoBusy || isProbing) {
    server.send(409, "application/json", "{\"status\":\"busy\"}");
    return;
  }
  pendingWebScan = true;
  logCam("Web /trigger queued");
  server.sendHeader("Cache-Control", "no-store");
  server.send(202, "application/json", "{\"status\":\"queued\"}");
}

void handleServoTest() {
  if (isScanning || isServoBusy || isProbing || pendingWebServo != '\0') {
    server.send(409, "application/json", "{\"status\":\"busy\"}");
    return;
  }
  String lid = server.arg("lid");
  lid.trim();
  lid.toUpperCase();
  if (lid == "T" || lid == "R") {
    pendingWebServo = lid[0];
    logCam("Web servo test queued: " + lid, false);
    server.sendHeader("Cache-Control", "no-store");
    server.send(202, "application/json", "{\"status\":\"queued\",\"lid\":\"" + lid + "\"}");
  } else {
    server.send(400, "application/json", "{\"error\":\"use ?lid=T or ?lid=R\"}");
  }
}

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

// ============================================================================
// 10. UART COMMAND DISPATCHER, SETUP & MAIN LOOP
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

  // 0. Load saved AI provider/model config from NVS flash
  loadAiConfig();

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
  server.on("/ai/config", HTTP_GET, handleAiConfig);
  server.on("/ai/save", HTTP_POST, handleAiSave);
  server.on("/ai/probe", HTTP_POST, handleAiProbe);
  server.on("/ai/reset", HTTP_POST, handleAiReset);
  server.begin();
  logCam("HTTP server started on port 80");

  sendIpToUno();
}

void loop() {
  server.handleClient();

  if (pendingWebScan) {
    pendingWebScan = false;
    String res = runAiClassification();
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
      String res = runAiClassification();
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