#include <LiquidCrystal.h>
#include <SoftwareSerial.h>
#include <EEPROM.h>
#include <avr/pgmspace.h>

// ============================================================================
// 1. HARDWARE PIN MAP (Servos moved to ESP32-CAM IO14 & IO13 -> Zero Jitter!)
// ============================================================================
// LCD Keypad Shield fixed pins: RS=8, E=9, D4=4, D5=5, D6=6, D7=7, Keypad=A0
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);
const int PIN_KEYPAD = A0;

// External peripherals on Arduino Uno
const int PIN_TRIG   = A1;  // HC-SR04 TRIG
const int PIN_ECHO   = A2;  // HC-SR04 ECHO
const int PIN_CAM_RX = A3;  // Connect to ESP32-CAM U0T (TX)
const int PIN_CAM_TX = A4;  // Connect to ESP32-CAM U0R (RX) via 1k+2k divider
// Note: A5, D2, D3, D11, D12 are now completely FREE (servos are on ESP32 IO14/IO13)

// ============================================================================
// 2. SYSTEM CONSTANTS & EEPROM LAYOUT
// ============================================================================
const uint32_t UART_BAUD             = 9600;
const int MIN_OPEN_ANGLE             = 20;
const int MAX_OPEN_ANGLE             = 130;
const int ANGLE_STEP                 = 5;
const unsigned long OPEN_DURATION_MS = 3500;
const unsigned long AUTO_COOLDOWN_MS = 2500;
const unsigned long SCAN_TIMEOUT_MS  = 45000;
const unsigned long IP_RETRY_POLL_MS = 5000;

// Require 2 consecutive ultrasonic readings <= triggerDistCm (~600ms) to filter noise
const uint8_t AUTO_STABLE_READS = 2;

const byte EEPROM_MAGIC = 0x5A;
const int ADDR_MAGIC    = 0;
const int ADDR_TRASH    = 1;
const int ADDR_RECYC    = 2;
const int ADDR_DIST     = 3;

// ============================================================================
// 3. ENUMS & GLOBAL STATE (Zero Arduino String -> Ultra-Low SRAM Usage)
// ============================================================================
enum Page {
  PAGE_AUTO_MODE = 0, // Page 1 (Default at power-on): Ultrasonic auto-scan + SELECT override
  PAGE_BTN_MODE,      // Page 2: Manual button scan only
  PAGE_SET_TRASH,     // Page 3: Trash lid angle calibration (ESP32 IO14)
  PAGE_SET_RECYC,     // Page 4: Recycle lid angle calibration (ESP32 IO13)
  PAGE_CAM_IP,        // Page 5: ESP32-CAM IP & Wi-Fi status
  PAGE_DEBUG_MODE,    // Page 6: Peripheral hardware self-test
  PAGE_COUNT
};

enum DebugItem {
  DBG_ALL = 0,
  DBG_TRASH_SRV,
  DBG_RECYC_SRV,
  DBG_ULTRASONIC,
  DBG_CAM_LINK,
  DBG_KEYPAD,
  DBG_COUNT
};

enum Key {
  KEY_NONE = 0,
  KEY_RIGHT,
  KEY_UP,
  KEY_DOWN,
  KEY_LEFT,
  KEY_SELECT
};

SoftwareSerial camSerial(PIN_CAM_RX, PIN_CAM_TX);

int trashOpenAngle = 75;
int recycOpenAngle = 75;
int triggerDistCm  = 15;

Page currentPage         = PAGE_AUTO_MODE; // Boot directly into Ultrasonic Auto Mode
Key  lastStableKey       = KEY_NONE;
uint8_t currentDebugItem = DBG_ALL;

char camIpText[17]       = "WAITING.. [SEL]";
char lastResultShort[17] = "AWAITING SCAN";
char bgRxBuf[72];
uint8_t bgRxLen          = 0;

bool camWifiReady        = false;
bool camHardwareOk       = true;

unsigned long lastAutoScanMs = 0;
unsigned long lastAutoLcdMs  = 0;
unsigned long lastIpPollMs   = 0;
int lastMeasuredCm           = -1;
uint8_t autoDetectStreak     = 0;

// Forward declarations
void renderPage();
void onEnterPage();
void updateCamIpState(const char* ipVal);

// ============================================================================
// 4. DUAL-BOARD SERIAL LOGGER & STRING HELPERS (PROGMEM-Backed)
// ============================================================================
void logUnoP(const __FlashStringHelper* msg, bool forwardToCam = true) {
  Serial.print('[');
  Serial.print(millis());
  Serial.print(F("ms] [UNO] "));
  Serial.println(msg);

  if (forwardToCam) {
    camSerial.print(F("LOG:"));
    camSerial.println(msg);
  }
}

void logUnoC(const char* msg, bool forwardToCam = true) {
  Serial.print('[');
  Serial.print(millis());
  Serial.print(F("ms] [UNO] "));
  Serial.println(msg);

  if (forwardToCam) {
    camSerial.print(F("LOG:"));
    camSerial.println(msg);
  }
}

void printCamLineToUsb(const char* line) {
  Serial.print('[');
  Serial.print(millis());
  Serial.print(F("ms] [CAM] "));
  if (strncmp_P(line, PSTR("LOG:"), 4) == 0) {
    Serial.println(line + 4);
  } else {
    Serial.println(line);
  }
}

void trimInPlace(char* s) {
  char* start = s;
  while (*start == ' ' || *start == '\t' || *start == '\r' || *start == '\n') {
    start++;
  }
  if (start != s) {
    memmove(s, start, strlen(start) + 1);
  }
  int len = strlen(s);
  while (len > 0 && (s[len - 1] == ' ' || s[len - 1] == '\t' || s[len - 1] == '\r' || s[len - 1] == '\n')) {
    s[--len] = '\0';
  }
}

bool isValidIpString(const char* ip) {
  if (strlen(ip) < 7) return false;
  if (strncmp_P(ip, PSTR("NO_"), 3) == 0)  return false;
  if (strncmp_P(ip, PSTR("WIFI"), 4) == 0) return false;
  if (strncmp_P(ip, PSTR("WAIT"), 4) == 0) return false;
  return (strchr(ip, '.') != nullptr);
}

// ============================================================================
// 5. 16x2 LCD DISPLAY DRIVER (Supports Flash F() & RAM char*)
// ============================================================================
void printLineP(int row, const __FlashStringHelper* text) {
  char buf[17];
  PGM_P p = reinterpret_cast<PGM_P>(text);
  uint8_t i = 0;
  for (; i < 16; i++) {
    char c = pgm_read_byte(p + i);
    if (c == '\0') break;
    buf[i] = c;
  }
  while (i < 16) buf[i++] = ' ';
  buf[16] = '\0';
  lcd.setCursor(0, row);
  lcd.print(buf);
}

void printLineC(int row, const char* text) {
  char buf[17];
  uint8_t i = 0;
  for (; i < 16 && text[i] != '\0'; i++) {
    buf[i] = text[i];
  }
  while (i < 16) buf[i++] = ' ';
  buf[16] = '\0';
  lcd.setCursor(0, row);
  lcd.print(buf);
}

void showLcd(const __FlashStringHelper* l1, const __FlashStringHelper* l2) {
  printLineP(0, l1);
  printLineP(1, l2);
}

void showLcd(const __FlashStringHelper* l1, const char* l2) {
  printLineP(0, l1);
  printLineC(1, l2);
}

void showLcd(const char* l1, const __FlashStringHelper* l2) {
  printLineC(0, l1);
  printLineP(1, l2);
}

void showLcd(const char* l1, const char* l2) {
  printLineC(0, l1);
  printLineC(1, l2);
}

// ============================================================================
// 6. EEPROM SETTINGS PERSISTENCE & ESP32 ANGLE SYNC
// ============================================================================
void sendAnglesToCam() {
  char cmd[24];
  snprintf_P(cmd, sizeof(cmd), PSTR("CFG:%d:%d"), trashOpenAngle, recycOpenAngle);
  camSerial.println(cmd);
}

void saveSettings() {
  EEPROM.update(ADDR_MAGIC, EEPROM_MAGIC);
  EEPROM.update(ADDR_TRASH, (byte)trashOpenAngle);
  EEPROM.update(ADDR_RECYC, (byte)recycOpenAngle);
  EEPROM.update(ADDR_DIST,  (byte)triggerDistCm);
  sendAnglesToCam();
}

void loadSettings() {
  if (EEPROM.read(ADDR_MAGIC) == EEPROM_MAGIC) {
    int t = EEPROM.read(ADDR_TRASH);
    int r = EEPROM.read(ADDR_RECYC);
    int d = EEPROM.read(ADDR_DIST);
    if (t >= MIN_OPEN_ANGLE && t <= MAX_OPEN_ANGLE) trashOpenAngle = t;
    if (r >= MIN_OPEN_ANGLE && r <= MAX_OPEN_ANGLE) recycOpenAngle = r;
    if (d >= 5 && d <= 40) triggerDistCm = d;
  } else {
    EEPROM.update(ADDR_MAGIC, EEPROM_MAGIC);
    EEPROM.update(ADDR_TRASH, (byte)trashOpenAngle);
    EEPROM.update(ADDR_RECYC, (byte)recycOpenAngle);
    EEPROM.update(ADDR_DIST,  (byte)triggerDistCm);
  }
}

// ============================================================================
// 7. LCD KEYPAD SHIELD BUTTON READER & ULTRASONIC SENSOR
// ============================================================================
Key readRawKey() {
  int val = analogRead(PIN_KEYPAD);
  if (val < 60)  return KEY_RIGHT;
  if (val < 200) return KEY_UP;
  if (val < 400) return KEY_DOWN;
  if (val < 600) return KEY_LEFT;
  if (val < 850) return KEY_SELECT;
  return KEY_NONE;
}

Key pollKeyPress() {
  Key k1 = readRawKey();
  if (k1 == lastStableKey) return KEY_NONE;

  delay(35);
  Key k2 = readRawKey();
  if (k1 != k2) return KEY_NONE;

  lastStableKey = k2;
  return k2; // Fires once on press edge
}

int readDistanceCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  unsigned long duration = pulseIn(PIN_ECHO, HIGH, 25000);
  if (duration == 0) return -1;
  return (int)(duration / 58UL);
}

// ============================================================================
// 8. REMOTE SERVO CONTROL OVER UART (ESP32-CAM Drives IO14 & IO13 via HW PWM)
// ============================================================================
bool requestCamServoCycle(char lid, int openAngle, unsigned long holdMs) {
  while (camSerial.available() > 0) {
    camSerial.read();
  }
  bgRxLen = 0;

  char cmd[28];
  snprintf_P(cmd, sizeof(cmd), PSTR("ACT:%c:%d:%lu"), lid, openAngle, holdMs);
  camSerial.println(cmd);

  // Wait for "SRV:DONE:<lid>" acknowledgement from ESP32-CAM
  unsigned long timeoutMs = holdMs + 4500UL;
  unsigned long start = millis();
  char line[72];
  uint8_t idx = 0;

  while (millis() - start < timeoutMs) {
    while (camSerial.available() > 0) {
      char c = camSerial.read();
      if (c == '\n') {
        line[idx] = '\0';
        idx = 0;
        trimInPlace(line);
        if (line[0] != '\0') {
          printCamLineToUsb(line);
          if (strncmp_P(line, PSTR("IP:"), 3) == 0) {
            updateCamIpState(line + 3);
          } else if (strncmp_P(line, PSTR("SRV:DONE:"), 9) == 0) {
            return true;
          }
        }
      } else if (c != '\r' && idx < sizeof(line) - 1) {
        line[idx++] = c;
      }
    }
    delay(10);
  }

  logUnoP(F("WARN: Servo ACK timeout from CAM"), false);
  return false;
}

void actuateLidCycle(bool isRecycle, const char* itemLabel) {
  char lid      = isRecycle ? 'R' : 'T';
  int openAngle = isRecycle ? recycOpenAngle : trashOpenAngle;
  char line1[17];
  char line2[17];
  char logBuf[52];

  snprintf_P(line1, sizeof(line1), isRecycle ? PSTR("RECYCLE|%s") : PSTR("TRASH|%s"), itemLabel);
  snprintf_P(line2, sizeof(line2), PSTR("LID OPEN %dd"), openAngle);
  snprintf_P(logBuf, sizeof(logBuf),
             isRecycle ? PSTR("TX ACT RECYCLE %s (%dd)") : PSTR("TX ACT TRASH %s (%dd)"),
             itemLabel, openAngle);

  logUnoC(logBuf, false);
  showLcd(line1, line2);

  bool ok = requestCamServoCycle(lid, openAngle, OPEN_DURATION_MS);
  if (ok) {
    logUnoP(isRecycle ? F("RECYCLE lid cycle OK") : F("TRASH lid cycle OK"), false);
  } else {
    showLcd(line1, F("CAM UART TIMEOUT"));
    delay(1500);
  }
}

void testSingleServo(bool isTrash) {
  char line2[17];
  char logBuf[36];
  char lid = isTrash ? 'T' : 'R';
  int ang  = isTrash ? trashOpenAngle : recycOpenAngle;

  snprintf_P(line2, sizeof(line2),
             isTrash ? PSTR("IO14: 0->%d->0d") : PSTR("IO13: 0->%d->0d"), ang);
  snprintf_P(logBuf, sizeof(logBuf),
             isTrash ? PSTR("Test TRASH(IO14) -> %dd") : PSTR("Test RECYC(IO13) -> %dd"), ang);
  logUnoC(logBuf, false);

  showLcd(isTrash ? F("TEST TRASH LID") : F("TEST RECYC LID"), line2);
  bool ok = requestCamServoCycle(lid, ang, 1500);
  if (!ok) {
    showLcd(F("SERVO CMD FAIL"), F("Check A3/A4/CAM"));
    delay(1500);
  }
}

// ============================================================================
// 9. LCD MENU & PAGE RENDERER (Page 1 = Default Auto Ultrasonic Mode)
// ============================================================================
void renderPage() {
  char line1[17];
  char line2[17];

  switch (currentPage) {
    case PAGE_AUTO_MODE:
      if (!camHardwareOk) {
        showLcd(F("1.AUTO [CAM ERR]"), F("Check CAM Cable"));
        break;
      }
      if (!camWifiReady) {
        showLcd(F("1.AUTO [NO WIFI]"), F("Waiting CAM IP.."));
        break;
      }
      if (lastMeasuredCm > 0) {
        snprintf_P(line1, sizeof(line1), PSTR("1.AUTO     %3dcm"), lastMeasuredCm);
      } else {
        strcpy_P(line1, PSTR("1.AUTO      --cm"));
      }
      snprintf_P(line2, sizeof(line2), PSTR("TRIG<=%dcm [<>]"), triggerDistCm);
      showLcd(line1, line2);
      break;

    case PAGE_BTN_MODE:
      if (!camHardwareOk) {
        showLcd(F("2.SCAN [CAM ERR]"), F("Check CAM Cable"));
      } else if (!camWifiReady) {
        showLcd(F("2.SCAN [NO WIFI]"), F("Wait IP / [SEL]"));
      } else {
        showLcd(F("2.SCAN  [SEL=GO]"), lastResultShort);
      }
      break;

    case PAGE_SET_TRASH:
      snprintf_P(line2, sizeof(line2), PSTR("%03d  [<>] SEL:T"), trashOpenAngle);
      showLcd(F("3.TRASH IO14 ANG"), line2);
      break;

    case PAGE_SET_RECYC:
      snprintf_P(line2, sizeof(line2), PSTR("%03d  [<>] SEL:T"), recycOpenAngle);
      showLcd(F("4.RECYC IO13 ANG"), line2);
      break;

    case PAGE_CAM_IP:
      showLcd(F("5.CAM LINK"), camIpText);
      break;

    case PAGE_DEBUG_MODE:
      printLineP(0, F("6.HW DEBUG MODE"));
      switch (currentDebugItem) {
        case DBG_ALL:        printLineP(1, F("ALL(1-4) [<>SEL]")); break;
        case DBG_TRASH_SRV:  printLineP(1, F("TRASH IO14[<>SL]")); break;
        case DBG_RECYC_SRV:  printLineP(1, F("RECYC IO13[<>SL]")); break;
        case DBG_ULTRASONIC: printLineP(1, F("ULTRASON [<>SEL]")); break;
        case DBG_CAM_LINK:   printLineP(1, F("CAM+WIFI [<>SEL]")); break;
        case DBG_KEYPAD:     printLineP(1, F("KEYPAD A0[<>SEL]")); break;
        default: break;
      }
      break;

    default:
      break;
  }
}

// ============================================================================
// 10. ESP32-CAM UART PROTOCOL & SCAN CYCLE
// ============================================================================
bool handleScanStepLine(const char* line) {
  if (strcmp_P(line, PSTR("STEP:WIFI")) == 0) {
    showLcd(F("STEP 1/4: WIFI"), F("Connecting..."));
    return true;
  } else if (strcmp_P(line, PSTR("STEP:SNAP")) == 0) {
    showLcd(F("STEP 2/4: PHOTO"), F("Hold item steady"));
    return true;
  } else if (strcmp_P(line, PSTR("STEP:B64")) == 0) {
    showLcd(F("STEP 3/4: ENCODE"), F("Preparing image"));
    return true;
  } else if (strcmp_P(line, PSTR("STEP:API")) == 0) {
    showLcd(F("STEP 4/4: AI-NIM"), F("TWN sorting..."));
    return true;
  }
  return false;
}

void parseResLine(const char* line,
                  char* cat, size_t catSz,
                  char* itemEn, size_t itemSz,
                  char* info, size_t infoSz) {
  cat[0]    = '\0';
  itemEn[0] = '\0';
  info[0]   = '\0';

  const char* body = line + 4; // skip "RES:"
  const char* c1 = strchr(body, ':');
  if (!c1) {
    strncpy(cat, body, catSz - 1);
    cat[catSz - 1] = '\0';
    return;
  }

  size_t len1 = (size_t)(c1 - body);
  if (len1 >= catSz) len1 = catSz - 1;
  memcpy(cat, body, len1);
  cat[len1] = '\0';

  const char* c2 = strchr(c1 + 1, ':');
  if (!c2) {
    strncpy(info, c1 + 1, infoSz - 1);
    info[infoSz - 1] = '\0';
    return;
  }

  size_t len2 = (size_t)(c2 - (c1 + 1));
  if (len2 >= itemSz) len2 = itemSz - 1;
  memcpy(itemEn, c1 + 1, len2);
  itemEn[len2] = '\0';

  strncpy(info, c2 + 1, infoSz - 1);
  info[infoSz - 1] = '\0';
}

void updateCamIpState(const char* ipVal) {
  strncpy(camIpText, ipVal, sizeof(camIpText) - 1);
  camIpText[sizeof(camIpText) - 1] = '\0';

  bool wasReady = camWifiReady;
  camWifiReady  = isValidIpString(camIpText);
  if (camWifiReady && !wasReady) {
    char msg[40];
    snprintf_P(msg, sizeof(msg), PSTR("CAM WiFi Ready! IP=%s"), camIpText);
    logUnoC(msg, false);
    sendAnglesToCam();
  }
  if (currentPage == PAGE_CAM_IP || currentPage == PAGE_BTN_MODE || currentPage == PAGE_AUTO_MODE) {
    renderPage();
  }
}

void applyScanResult(const char* finalCategory, const char* finalLabel, const char* finalInfo) {
  if (strcmp_P(finalInfo, PSTR("CAM_INIT")) == 0) {
    camHardwareOk = false;
  } else if (strcmp_P(finalInfo, PSTR("WIFI")) == 0) {
    camWifiReady = false;
  }

  bool isRecycle = (strcmp_P(finalCategory, PSTR("RECYCLE")) == 0);
  bool isTrash   = (strcmp_P(finalCategory, PSTR("TRASH")) == 0);

  if (isRecycle || isTrash) {
    camHardwareOk = true;
    camWifiReady  = true;
    snprintf_P(lastResultShort, sizeof(lastResultShort), PSTR("%s %s"), finalCategory, finalLabel);
    actuateLidCycle(isRecycle, finalLabel);
  } else if (strcmp_P(finalCategory, PSTR("TIMEOUT")) == 0) {
    strcpy_P(lastResultShort, PSTR("ERR:TIMEOUT"));
    logUnoP(F("ERR: Scan timeout waiting CAM"));
    showLcd(F("ERROR: TIMEOUT"), F("Check CAM / WiFi"));
    delay(2500);
  } else if (strcmp_P(finalCategory, PSTR("UNKNOWN")) == 0) {
    strcpy_P(lastResultShort, PSTR("NO MATCH"));
    logUnoP(F("WARN: AI item unclear"));
    showLcd(F("ITEM UNCLEAR"), F("NO LID OPENED"));
    delay(2500);
  } else {
    char l1[17], l2[17], msg[48];
    if (strcmp_P(finalCategory, PSTR("ERR")) == 0) {
      snprintf_P(lastResultShort, sizeof(lastResultShort), PSTR("ERR:%s"), finalInfo);
    } else {
      snprintf_P(lastResultShort, sizeof(lastResultShort), PSTR("ERR:%s"), finalCategory);
    }
    snprintf_P(msg, sizeof(msg), PSTR("ERR Cat=%s Info=%s"), finalCategory, finalInfo);
    logUnoC(msg);
    snprintf_P(l1, sizeof(l1), PSTR("ERROR: %s"), finalCategory);
    snprintf_P(l2, sizeof(l2), PSTR("Info: %s"), finalInfo);
    showLcd(l1, l2);
    delay(2800);
  }

  lastAutoScanMs   = millis();
  lastAutoLcdMs    = millis();
  autoDetectStreak = 0;
  renderPage();
}

void handleIncomingCamLine(const char* line) {
  printCamLineToUsb(line);

  if (strcmp_P(line, PSTR("LOG:Camera init OK")) == 0) {
    camHardwareOk = true;
    renderPage();
    return;
  }

  if (strncmp_P(line, PSTR("IP:"), 3) == 0) {
    updateCamIpState(line + 3);
    return;
  }

  if (handleScanStepLine(line)) {
    return;
  }

  if (strncmp_P(line, PSTR("RES:"), 4) == 0) {
    char cat[12], label[12], info[18];
    parseResLine(line, cat, sizeof(cat), label, sizeof(label), info, sizeof(info));
    if (label[0] == '\0') strcpy_P(label, PSTR("---"));
    applyScanResult(cat, label, info);
  }
}

void pollBackgroundCamMessages() {
  while (camSerial.available() > 0) {
    char c = camSerial.read();
    if (c == '\n') {
      bgRxBuf[bgRxLen] = '\0';
      trimInPlace(bgRxBuf);
      if (bgRxBuf[0] != '\0') {
        handleIncomingCamLine(bgRxBuf);
      }
      bgRxLen = 0;
    } else if (c != '\r' && bgRxLen < sizeof(bgRxBuf) - 1) {
      bgRxBuf[bgRxLen++] = c;
    }
  }
}

bool requestIpFromCam(unsigned long timeoutMs = 6000) {
  logUnoP(F("Requesting IP (GETIP)"), false);
  if (currentPage == PAGE_CAM_IP) {
    showLcd(F("5.CAM LINK"), F("Requesting..."));
  }
  camSerial.println(F("GETIP"));

  unsigned long start = millis();
  char line[72];
  uint8_t idx = 0;

  while (millis() - start < timeoutMs) {
    while (camSerial.available() > 0) {
      char c = camSerial.read();
      if (c == '\n') {
        line[idx] = '\0';
        idx = 0;
        trimInPlace(line);
        if (line[0] != '\0') {
          printCamLineToUsb(line);
          if (strcmp_P(line, PSTR("LOG:Camera init OK")) == 0) {
            camHardwareOk = true;
          } else if (strncmp_P(line, PSTR("IP:"), 3) == 0) {
            updateCamIpState(line + 3);
            if (camWifiReady) return true;
          }
        }
      } else if (c != '\r' && idx < sizeof(line) - 1) {
        line[idx++] = c;
      }
    }
    delay(10);
  }

  if (!camWifiReady && strcmp_P(camIpText, PSTR("WIFI RETRY..")) != 0) {
    strcpy_P(camIpText, PSTR("NO REPLY"));
    logUnoP(F("GETIP timed out"), false);
  }
  renderPage();
  return camWifiReady;
}

void executeScanCycle(const char* triggerSource) {
  if (!camWifiReady) {
    showLcd(F("CHECKING WIFI.."), F("Syncing CAM IP"));
    if (!requestIpFromCam(3000)) {
      logUnoP(F("Blocked scan: WiFi not ready"), false);
      showLcd(F("CAM/WIFI NOT RDY"), F("Check Page 5 IP"));
      delay(2000);
      renderPage();
      return;
    }
  }

  while (camSerial.available() > 0) {
    camSerial.read();
  }
  bgRxLen = 0;

  {
    char msg[48];
    snprintf_P(msg, sizeof(msg), PSTR("Start scan (%s) -> TX SCAN"), triggerSource);
    logUnoC(msg, false);
  }
  showLcd(F("SCANNING..."), F("TWN-EPA CHECK"));
  camSerial.println(F("SCAN"));

  unsigned long start = millis();
  char line[72];
  uint8_t idx = 0;

  char finalCategory[12];
  char finalLabel[12];
  char finalInfo[18];
  strcpy_P(finalCategory, PSTR("TIMEOUT"));
  strcpy_P(finalLabel, PSTR("---"));
  finalInfo[0] = '\0';

  bool done = false;
  while (!done && (millis() - start < SCAN_TIMEOUT_MS)) {
    while (camSerial.available() > 0) {
      char c = camSerial.read();
      if (c == '\n') {
        line[idx] = '\0';
        idx = 0;
        trimInPlace(line);
        if (line[0] != '\0') {
          printCamLineToUsb(line);

          if (strncmp_P(line, PSTR("IP:"), 3) == 0) {
            updateCamIpState(line + 3);
          } else if (handleScanStepLine(line)) {
            // LCD updated by step handler
          } else if (strncmp_P(line, PSTR("RES:"), 4) == 0) {
            parseResLine(line, finalCategory, sizeof(finalCategory),
                         finalLabel, sizeof(finalLabel),
                         finalInfo, sizeof(finalInfo));
            if (finalLabel[0] == '\0') strcpy_P(finalLabel, PSTR("---"));
            done = true;
            break;
          }
        }
      } else if (c != '\r' && idx < sizeof(line) - 1) {
        line[idx++] = c;
      }
    }
    delay(10);
  }

  applyScanResult(finalCategory, finalLabel, finalInfo);
}

// ============================================================================
// 11. HARDWARE DEBUG / PERIPHERAL SELF-TEST MODE
// ============================================================================
bool runDebugServo(bool isTrash, uint8_t stepNum, uint8_t totalSteps) {
  char line1[17];
  char line2[17];
  char logBuf[52];
  char lid = isTrash ? 'T' : 'R';
  int ang  = isTrash ? trashOpenAngle : recycOpenAngle;

  if (totalSteps > 1) {
    snprintf_P(line1, sizeof(line1),
               isTrash ? PSTR("[%d/%d] TRASH SRV") : PSTR("[%d/%d] RECYC SRV"),
               stepNum, totalSteps);
  } else {
    strcpy_P(line1, isTrash ? PSTR("TEST: TRASH SRV") : PSTR("TEST: RECYC SRV"));
  }

  snprintf_P(line2, sizeof(line2),
             isTrash ? PSTR("CAM IO14: %dd") : PSTR("CAM IO13: %dd"), ang);
  snprintf_P(logBuf, sizeof(logBuf),
             isTrash ? PSTR("DBG [TRASH SRV] CAM IO14 0->%d->0") : PSTR("DBG [RECYC SRV] CAM IO13 0->%d->0"), ang);
  logUnoC(logBuf, false);
  showLcd(line1, line2);

  bool ok = requestCamServoCycle(lid, ang, 1100);
  showLcd(line1, ok ? F("ACK OK (Check!)") : F("FAIL:NO CAM ACK"));
  delay(800);
  return ok;
}

bool runDebugUltrasonic(uint8_t stepNum, uint8_t totalSteps) {
  char line1[17];
  char line2[17];
  char logBuf[52];

  if (totalSteps > 1) {
    snprintf_P(line1, sizeof(line1), PSTR("[%d/%d] ULTRASON"), stepNum, totalSteps);
  } else {
    strcpy_P(line1, PSTR("TEST: ULTRASONIC"));
  }

  logUnoP(F("DBG [ULTRASONIC] Sampling A1/A2..."), false);
  showLcd(line1, F("Wave hand @A1/A2"));
  delay(600);

  uint8_t validCount = 0;
  int minD = 999;
  int maxD = 0;

  for (uint8_t i = 1; i <= 12; i++) {
    int d = readDistanceCm();
    if (d > 0 && d < 400) {
      validCount++;
      if (d < minD) minD = d;
      if (d > maxD) maxD = d;
      snprintf_P(line2, sizeof(line2), PSTR("Now:%3dcm (%2d/12)"), d, i);
    } else {
      snprintf_P(line2, sizeof(line2), PSTR("NO ECHO  (%2d/12)"), i);
    }
    showLcd(line1, line2);
    delay(220);
  }

  bool ok = (validCount >= 3);
  if (ok) {
    snprintf_P(logBuf, sizeof(logBuf), PSTR("DBG [ULTRASONIC] PASS %d/12 (%d-%dcm)"), validCount, minD, maxD);
    logUnoC(logBuf, false);
    snprintf_P(line2, sizeof(line2), PSTR("PASS %d-%dcm"), minD, maxD);
  } else {
    snprintf_P(logBuf, sizeof(logBuf), PSTR("DBG [ULTRASONIC] FAIL valid=%d/12"), validCount);
    logUnoC(logBuf, false);
    strcpy_P(line2, PSTR("FAIL Chk A1/A2"));
  }
  showLcd(line1, line2);
  delay(1200);
  return ok;
}

void runDebugCamLink(uint8_t stepNum, uint8_t totalSteps, bool& uartOk, bool& camOk, bool& wifiOk) {
  char line1[17];
  char line2[17];
  char logBuf[52];

  uartOk = false;
  camOk  = false;
  wifiOk = false;

  if (totalSteps > 1) {
    snprintf_P(line1, sizeof(line1), PSTR("[%d/%d] CAM+WIFI"), stepNum, totalSteps);
  } else {
    strcpy_P(line1, PSTR("TEST: CAM & WIFI"));
  }

  logUnoP(F("DBG [CAM+WIFI] Sending DIAG via A3/A4"), false);
  showLcd(line1, F("Ping ESP32 UART."));

  while (camSerial.available() > 0) camSerial.read();
  bgRxLen = 0;
  camSerial.println(F("DIAG"));

  unsigned long start = millis();
  bool sentFallback = false;
  char line[72];
  uint8_t idx = 0;
  int heapKb = -1;

  while (millis() - start < 3200) {
    if (!sentFallback && !uartOk && (millis() - start >= 1500)) {
      sentFallback = true;
      camSerial.println(F("GETIP"));
    }

    while (camSerial.available() > 0) {
      char c = camSerial.read();
      if (c == '\n') {
        line[idx] = '\0';
        idx = 0;
        trimInPlace(line);
        if (line[0] != '\0') {
          printCamLineToUsb(line);

          // Format: DIAG:<CAM_OK/ERR>:<WIFI_OK/NO>:<IP>:<HEAP_KB>
          if (strncmp_P(line, PSTR("DIAG:"), 5) == 0) {
            uartOk = true;
            const char* p1 = line + 5;
            camOk = (strncmp_P(p1, PSTR("OK"), 2) == 0);

            const char* c1 = strchr(p1, ':');
            if (c1) {
              const char* p2 = c1 + 1;
              wifiOk = (strncmp_P(p2, PSTR("OK"), 2) == 0);
              const char* c2 = strchr(p2, ':');
              if (c2) {
                const char* p3 = c2 + 1;
                const char* c3 = strchr(p3, ':');
                char ipBuf[17];
                size_t ipLen = c3 ? (size_t)(c3 - p3) : strlen(p3);
                if (ipLen >= sizeof(ipBuf)) ipLen = sizeof(ipBuf) - 1;
                memcpy(ipBuf, p3, ipLen);
                ipBuf[ipLen] = '\0';
                updateCamIpState(ipBuf);
                if (c3) heapKb = atoi(c3 + 1);
              }
            }
            camHardwareOk = camOk;
            camWifiReady  = wifiOk;
            goto diag_done;
          } else if (strncmp_P(line, PSTR("IP:"), 3) == 0) {
            uartOk = true;
            updateCamIpState(line + 3);
            wifiOk = camWifiReady;
            camOk  = camHardwareOk;
            goto diag_done;
          }
        }
      } else if (c != '\r' && idx < sizeof(line) - 1) {
        line[idx++] = c;
      }
    }
    delay(10);
  }

diag_done:
  if (!uartOk) {
    logUnoP(F("DBG [CAM+WIFI] FAIL: No UART reply (check A3/A4/GND)"), false);
    showLcd(line1, F("UART:NO REPLY!"));
  } else {
    snprintf_P(logBuf, sizeof(logBuf),
               PSTR("DBG [CAM+WIFI] UART=OK CAM=%s WIFI=%s HEAP=%dKB"),
               camOk ? "OK" : "ERR", wifiOk ? "OK" : "NO", heapKb);
    logUnoC(logBuf, false);
    snprintf_P(line2, sizeof(line2),
               PSTR("C:%s W:%s"),
               camOk ? "OK " : "ERR", wifiOk ? "OK" : "NO");
    showLcd(line1, line2);
  }
  delay(1500);
}

void runDebugKeypad() {
  char line2[17];
  char keyName[7];

  logUnoP(F("DBG [KEYPAD] Live A0 test (press SEL to exit)"), false);
  showLcd(F("KEYPAD [SEL=END]"), F("Release SEL..."));

  unsigned long waitStart = millis();
  while (readRawKey() != KEY_NONE && millis() - waitStart < 1500) {
    delay(20);
  }

  unsigned long lastActivity = millis();
  Key prevKey = KEY_NONE;

  while (millis() - lastActivity < 12000) {
    int adc = analogRead(PIN_KEYPAD);
    Key k = readRawKey();

    if (k == KEY_SELECT) {
      delay(35);
      if (readRawKey() == KEY_SELECT) {
        while (readRawKey() != KEY_NONE) delay(20);
        break;
      }
    }

    switch (k) {
      case KEY_RIGHT: strcpy_P(keyName, PSTR("RIGHT")); break;
      case KEY_UP:    strcpy_P(keyName, PSTR("UP"));    break;
      case KEY_DOWN:  strcpy_P(keyName, PSTR("DOWN"));  break;
      case KEY_LEFT:  strcpy_P(keyName, PSTR("LEFT"));  break;
      default:        strcpy_P(keyName, PSTR("NONE"));  break;
    }

    if (k != prevKey) {
      prevKey = k;
      lastActivity = millis();
      if (k != KEY_NONE) {
        char logBuf[32];
        snprintf_P(logBuf, sizeof(logBuf), PSTR("DBG [KEYPAD] A0=%d -> %s"), adc, keyName);
        logUnoC(logBuf, false);
      }
    }

    snprintf_P(line2, sizeof(line2), PSTR("A0:%4d -> %-5s"), adc, keyName);
    showLcd(F("KEYPAD [SEL=END]"), line2);
    delay(80);
  }

  lastStableKey = KEY_NONE;
  logUnoP(F("DBG [KEYPAD] Done"), false);
}

void runDebugTest() {
  bool s1Ok = false, s2Ok = false, usOk = false;
  bool uartOk = false, camOk = false, wifiOk = false;

  if (currentDebugItem == DBG_TRASH_SRV) {
    runDebugServo(true, 1, 1);
  } else if (currentDebugItem == DBG_RECYC_SRV) {
    runDebugServo(false, 1, 1);
  } else if (currentDebugItem == DBG_ULTRASONIC) {
    runDebugUltrasonic(1, 1);
  } else if (currentDebugItem == DBG_CAM_LINK) {
    runDebugCamLink(1, 1, uartOk, camOk, wifiOk);
  } else if (currentDebugItem == DBG_KEYPAD) {
    runDebugKeypad();
  } else {
    logUnoP(F("=== HW SELF-TEST ROUND START ==="), false);
    s1Ok = runDebugServo(true, 1, 4);
    s2Ok = runDebugServo(false, 2, 4);
    usOk = runDebugUltrasonic(3, 4);
    runDebugCamLink(4, 4, uartOk, camOk, wifiOk);

    bool srvOk = (s1Ok && s2Ok);
    char sum1[17];
    char sum2[17];
    char logBuf[64];
    snprintf_P(sum1, sizeof(sum1), PSTR("S:%s   US:%s"),
               srvOk ? "OK" : "ER",
               usOk  ? "OK" : "ER");
    snprintf_P(sum2, sizeof(sum2), PSTR("U:%s C:%s W:%s"),
               uartOk ? "OK" : "NO",
               camOk  ? "OK" : "ER",
               wifiOk ? "OK" : "NO");
    snprintf_P(logBuf, sizeof(logBuf),
               PSTR("=== SUMMARY: SRV=%s US=%s UART=%s CAM=%s WIFI=%s ==="),
               srvOk ? "OK" : "ERR", usOk ? "OK" : "ERR",
               uartOk ? "OK" : "NO", camOk ? "OK" : "ERR", wifiOk ? "OK" : "NO");
    logUnoC(logBuf, false);
    showLcd(sum1, sum2);

    unsigned long holdStart = millis();
    while (millis() - holdStart < 4000) {
      if (pollKeyPress() != KEY_NONE) break;
      delay(30);
    }
  }

  onEnterPage();
}

// ============================================================================
// 12. INPUT DISPATCHER, SETUP & MAIN LOOP
// ============================================================================
void onEnterPage() {
  autoDetectStreak = 0;
  lastAutoLcdMs    = millis();
  lastAutoScanMs   = millis();
  lastIpPollMs     = millis();
  renderPage();
}

void handleButtonInput(Key key) {
  if (key == KEY_NONE) return;
  char msg[36];

  if (key == KEY_UP) {
    currentPage = (Page)((currentPage + PAGE_COUNT - 1) % PAGE_COUNT);
    snprintf_P(msg, sizeof(msg), PSTR("Page -> %d"), (int)currentPage + 1);
    logUnoC(msg, false);
    onEnterPage();
    return;
  }

  if (key == KEY_DOWN) {
    currentPage = (Page)((currentPage + 1) % PAGE_COUNT);
    snprintf_P(msg, sizeof(msg), PSTR("Page -> %d"), (int)currentPage + 1);
    logUnoC(msg, false);
    onEnterPage();
    return;
  }

  if (key == KEY_LEFT) {
    if (currentPage == PAGE_AUTO_MODE) {
      triggerDistCm = max(5, triggerDistCm - 1);
      saveSettings();
      snprintf_P(msg, sizeof(msg), PSTR("Trig dist -> %dcm"), triggerDistCm);
      logUnoC(msg);
      renderPage();
    } else if (currentPage == PAGE_SET_TRASH) {
      trashOpenAngle = max(MIN_OPEN_ANGLE, trashOpenAngle - ANGLE_STEP);
      saveSettings();
      snprintf_P(msg, sizeof(msg), PSTR("Trash ang -> %d"), trashOpenAngle);
      logUnoC(msg);
      renderPage();
    } else if (currentPage == PAGE_SET_RECYC) {
      recycOpenAngle = max(MIN_OPEN_ANGLE, recycOpenAngle - ANGLE_STEP);
      saveSettings();
      snprintf_P(msg, sizeof(msg), PSTR("Recyc ang -> %d"), recycOpenAngle);
      logUnoC(msg);
      renderPage();
    } else if (currentPage == PAGE_DEBUG_MODE) {
      currentDebugItem = (currentDebugItem + DBG_COUNT - 1) % DBG_COUNT;
      renderPage();
    }
    return;
  }

  if (key == KEY_RIGHT) {
    if (currentPage == PAGE_AUTO_MODE) {
      triggerDistCm = min(40, triggerDistCm + 1);
      saveSettings();
      snprintf_P(msg, sizeof(msg), PSTR("Trig dist -> %dcm"), triggerDistCm);
      logUnoC(msg);
      renderPage();
    } else if (currentPage == PAGE_SET_TRASH) {
      trashOpenAngle = min(MAX_OPEN_ANGLE, trashOpenAngle + ANGLE_STEP);
      saveSettings();
      snprintf_P(msg, sizeof(msg), PSTR("Trash ang -> %d"), trashOpenAngle);
      logUnoC(msg);
      renderPage();
    } else if (currentPage == PAGE_SET_RECYC) {
      recycOpenAngle = min(MAX_OPEN_ANGLE, recycOpenAngle + ANGLE_STEP);
      saveSettings();
      snprintf_P(msg, sizeof(msg), PSTR("Recyc ang -> %d"), recycOpenAngle);
      logUnoC(msg);
      renderPage();
    } else if (currentPage == PAGE_DEBUG_MODE) {
      currentDebugItem = (currentDebugItem + 1) % DBG_COUNT;
      renderPage();
    }
    return;
  }

  if (key == KEY_SELECT) {
    if (currentPage == PAGE_AUTO_MODE || currentPage == PAGE_BTN_MODE) {
      executeScanCycle("Manual SEL");
    } else if (currentPage == PAGE_SET_TRASH) {
      testSingleServo(true);
      renderPage();
    } else if (currentPage == PAGE_SET_RECYC) {
      testSingleServo(false);
      renderPage();
    } else if (currentPage == PAGE_CAM_IP) {
      requestIpFromCam(6000);
    } else if (currentPage == PAGE_DEBUG_MODE) {
      runDebugTest();
    }
  }
}

void setup() {
  Serial.begin(UART_BAUD);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);

  loadSettings();

  lcd.begin(16, 2);
  showLcd(F("SMART SORT BIN"), F("ESP32 PWM v3"));

  camSerial.begin(UART_BAUD);
  delay(1200);

  char bootMsg[48];
  snprintf_P(bootMsg, sizeof(bootMsg),
             PSTR("Boot OK | P1=AUTO T=%d R=%d D=%d"),
             trashOpenAngle, recycOpenAngle, triggerDistCm);
  logUnoC(bootMsg);

  sendAnglesToCam();
  camSerial.println(F("GETIP"));
  lastIpPollMs = millis();
  onEnterPage();
}

void loop() {
  pollBackgroundCamMessages();
  handleButtonInput(pollKeyPress());

  if (!camWifiReady && (millis() - lastIpPollMs >= IP_RETRY_POLL_MS)) {
    lastIpPollMs = millis();
    camSerial.println(F("GETIP"));
  }

  // Page 1 (Default): Ultrasonic proximity auto-trigger
  if (currentPage == PAGE_AUTO_MODE && millis() - lastAutoLcdMs >= 300) {
    lastAutoLcdMs = millis();

    if (!camWifiReady || !camHardwareOk) {
      autoDetectStreak = 0;
      renderPage();
      return;
    }

    lastMeasuredCm = readDistanceCm();
    renderPage();

    bool detected = (lastMeasuredCm > 0 && lastMeasuredCm <= triggerDistCm);
    if (detected) {
      if (autoDetectStreak < 255) autoDetectStreak++;
    } else {
      autoDetectStreak = 0;
    }

    if (autoDetectStreak >= AUTO_STABLE_READS && (millis() - lastAutoScanMs > AUTO_COOLDOWN_MS)) {
      char src[24];
      snprintf_P(src, sizeof(src), PSTR("Auto %dcm"), lastMeasuredCm);
      executeScanCycle(src);
    }
  }
}