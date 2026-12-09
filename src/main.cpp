//AIOGauge >>> All-In-One-Oil-Gauge

/*
PCB fix:
- rotate screen connector 180°
- add resistor to temp (4.7k-5V)
- louder buzzer/tranzistor
- ESP32S3 without module + antenna (https://files.waveshare.com/wiki/ESP32-S3-Zero/ESP32-S3-Zero-Sch.pdf)
- relocate gps to back?/different faster?
- Write down sensor pinout to cable to PCB
*/

// ----- User Settings ----- (350, loads that if not saved)
int alarmTemp = 130; //above this temperature is alarm
float alarmPress = 1.0; //below this pressure is alarm
float pressSensMvPerBar = 400.0f; // PST-F 1 10 bar; web presets: 400 / 14.3 / 11.43
int tempSensType = 0; //0 = PST-F 1 (-40..150C), 1 = PST-F 2 (-40..140C)
bool useImperial = false; //true for imperial, false for metric
bool usePSI = false; //true for PSI, false for bar
bool invertOutput = false; //true for pressureOutput = normally floating
bool buzzerEna = true; //enable or disable
bool dragEna = false; //enable or disable
bool tftEnabled = true; //physical TFT on/off (phone can be the screen)
int tftRotation = 0; //TFT_eSPI rotation 0-3

//GPS Serial1 = ESP TX->17 (to GPS RXD), ESP RX<-18 (from GPS TXD)
//ADC I2C = SDA8, SCL9 via level shifter
//TFT SPI = MOSI11, CLK12, CS10, DC13, RST14
//BOSCH = TempA0+4.7k5v, PressA1
int pressureOutput = 15; //pressure alarm output pin, normally grounded
int buzzerOutput = 4;
int settA = 6, settB = 7;
int BL_PIN = 5;
int GPS_TX_PIN = 17; //ESP32 TX -> GPS RXD
int GPS_RX_PIN = 18; //ESP32 RX <- GPS TXD

//http://192.168.4.1/update for OTA, /log for logs
const char *otaSSID = "AIOGauge";
const char *otaPassword = "12345678";

// ----- Code -----
#include <TFT_eSPI.h>
#include <SPI.h>
#include "Free_Fonts.h"
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <SparkFunLSM6DS3.h>
#include <TinyGPS++.h>
#include <Preferences.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <AsyncWebSocket.h>
#include <ElegantOTA.h>
#include <LittleFS.h>

Preferences preferences;
TinyGPSPlus gps;
Adafruit_ADS1115 ads;
TFT_eSPI tft = TFT_eSPI();
LSM6DS3 myIMU(I2C_MODE, 0x6A);
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

uint16_t colorTemp = 0x0000, colorPress = 0x0000, dragTime = 0, color;
unsigned long valupdate = 0, dragStart = 0;
bool gpsReady = false, lastOPval = false;
volatile bool tftPowerPending = false;
#define GPS_CMD_MAX 128
char gpsCmdBuf[GPS_CMD_MAX];
volatile bool gpsCmdPending = false;
long tempVal = 140, speedVal = 0, DnowSpeed = 0, DlastSpeed = 0, lastTemp = 0, bright = 100,lastSpeed = -10;
float pressVal = 0, fG = -5.0, sG = -5.0, lastPress = 0;
int lastDot[2] = {175, 175};

// ----- Ride logging -----
#define RIDE_BUDGET_BYTES (400 * 1024)
#define RIDE_BUF_SAMPLES 64
#define LOG_SAMPLE_MS 500

struct __attribute__((packed)) LogSample {
  int16_t press_x100; // bar * 100
  int16_t temp_c;     // °C
  int16_t speed_kmh;  // km/h; -1 if GPS invalid
};

LogSample rideBuf[RIDE_BUF_SAMPLES];
size_t rideBufCount = 0;
fs::File rideFile;
uint16_t currentRideId = 0;
unsigned long logupdate = 0;
bool rideLogging = false;

// ----- Drag result overlay -----
unsigned long dragShowUntil = 0;
unsigned long dragShowCurrent = 0;
unsigned long dragShowBest = 0;
bool dragShowNewBest = false;

// G-force calibration. gHat is up while parked; fwdHat is the horizontal reading while speeding up. Lateral is derived from the cross product.
struct GVec { float x, y, z; };
bool gCalValid = false;
GVec gHat = {0, 0, 1};
GVec fwdHat = {0, 0, 1};
volatile uint8_t gCalCmd = 0; // 1 start, 2 cancel, 3 clear
uint8_t gCalState = 0;        // 0 idle, 1 still, 2 accel, 3 done, 4 fail
const char *gCalMsg = "Not calibrated";
const uint8_t GCAL_IDLE = 0, GCAL_STILL = 1, GCAL_ACCEL = 2, GCAL_DONE = 3, GCAL_FAIL = 4;

void drawCenterText(int centerX, int centerY, int textSize, uint16_t fColor, uint16_t bColor, String text);
void drawUI();
void TFT_SET_BL(uint8_t Value);
void applyTftPower();
void showDragOverlay();
bool gCalBusy();
void showGCalScreen();
void restoreGaugeFace();
void loadGCal();
void serviceGCal(float ax, float ay, float az);
void applyCalibratedG(float ax, float ay, float az);
String gCalToJson();
String liveToJson();
String formatDragMs(unsigned long ms);

// ----- Temperature Sensor Parameters -----
const float pullupResistor = 4600.0; //Pull-up resistor (ohms)
const float supplyVoltage = 5.0; //Supply voltage for the sensor circuit

// Temperature/Resistance Lookup table
const int tableSize = 20;
float temperatureTable[tableSize] = { -40, -30, -20, -10, 0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150 };
float resistanceTable[tableSize]  = { 44864, 25524, 15067, 9195, 5784, 3740, 2480, 1683, 1167, 824, 594, 434.9, 323.4, 244, 186.6, 144.5, 113.3, 89.9, 71.9, 58.1 };
float temperatureTable2[tableSize] = { -40, -30, -20, -10, 0, 10, 20, 25, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140 };
float resistanceTable2[tableSize]  = { 243241, 135753, 78716, 47258, 29287, 18684, 12240, 10000, 8218, 5642, 3955, 2826, 2055, 1519, 1141, 868.4, 669.9, 523.2, 413.3, 330.0 };

// ----- Pressure Sensor Parameters -----
// 0.5 V offset at 0 bar, ratiometric to 5 V. Scale is pressSensMvPerBar (web setting).
// PST-F 1 10 bar:  400 mV/bar   (0.5–4.5 V = 0–10 bar)
// PST-F 2 280 bar: 14.3 mV/bar  (0.5–4.5 V = 0–280 bar)
// PST-F 2 350 bar: 11.43 mV/bar (0.5–4.5 V = 0–350 bar)
const float PRESS_OFFSET_V = 0.5f;

// Function to linearly interpolate the temperature based on sensor resistance
float interpolateTemperature(float resistance) {
  //Pick the lookup table for the selected sensor (0 = PST-F 1, 1 = PST-F 2)
  const float *tTable = (tempSensType == 1) ? temperatureTable2 : temperatureTable;
  const float *rTable = (tempSensType == 1) ? resistanceTable2 : resistanceTable;
  if (resistance>rTable[0]) { //Check for out-of-range values
    return tTable[0];
  }
  if (resistance<rTable[tableSize-1]) {
    return tTable[tableSize-1];
  }
  for (int i = 0; i < tableSize - 1; i++) { //Find the segment in the table
    if (resistance <= rTable[i] && resistance >= rTable[i + 1]) {
      float t1 = tTable[i];
      float t2 = tTable[i + 1];
      float r1 = rTable[i];
      float r2 = rTable[i + 1];
      return t1 + (t2 - t1) * ((resistance - r1) / (r2 - r1)); //Linear interpolation formula
    }
  }
  return NAN; //Return NaN if interpolation fails
}

// ----- Misc funcs -----
//realtime logger
#define LOG_BUFFER_SIZE (50 * 1024)  // 50 KB
char *logBuffer = nullptr;
size_t logIndex = 0;
void logPrint(const char *str) {
  Serial.println(str);
  if (!logBuffer) return;
  size_t len = strlen(str);
  size_t needed = len + 1; //newline
  if (logIndex + needed >= LOG_BUFFER_SIZE) {
    logIndex = 0;
    logBuffer[0] = '\0';
  }
  memcpy(logBuffer + logIndex, str, len);
  logIndex += len;
  logBuffer[logIndex++] = '\n';
  logBuffer[logIndex] = '\0';
}
inline void logPrint(const __FlashStringHelper *str) {
  logPrint((const char*)str);
}
void logPrint(const String &str) {
    logPrint(str.c_str());
}

//Map function for float
float mapfloat(float x, float in_min, float in_max, float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

//Screen dimming (0 = off, 1–100 = brightness %)
void TFT_SET_BL(uint8_t Value) {
  if (Value > 100) {
    printf("TFT_SET_BL Error \r\n");
  } else {
    ledcWrite(BL_PIN, (uint32_t)(Value * 2.55f));
  }
}

void invalidateGaugeCaches() {
  lastTemp = -2;
  lastPress = -2;
  lastSpeed = -2;
  colorTemp = TFT_RED;
  colorPress = TFT_RED;
  lastDot[0] = 175;
  lastDot[1] = 175;
}

void applyTftPower() {
  tft.setRotation(tftRotation & 3);
  if (tftEnabled) {
    TFT_SET_BL((uint8_t)bright);
    if (gCalBusy()) {
      showGCalScreen();
    } else if (dragShowUntil != 0) {
      showDragOverlay();
    } else {
      tft.fillScreen(TFT_BLACK);
      drawUI();
      invalidateGaugeCaches();
    }
  } else {
    TFT_SET_BL(0);
  }
}

// ----- GPS auto-baud detect & configure -----
//Waits up to timeoutMs on the CURRENT Serial1 baud rate for a checksum-validNMEA sentence.
bool gpsBaudIsValid(uint32_t timeoutMs) {
  TinyGPSPlus probe;
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    while (Serial1.available() > 0) {
      if (probe.encode(Serial1.read())) {
        return true; //got a full, checksum-valid sentence at this baud
      }
    }
  }
  return false;
}

//Sends the CASIC config strings to reconfigure the ATGM336H module.
void sendGPSConfig() {
  //Serial1.println("$PCAS04,1*18"); //GPS only (no BDS/GLONASS)
  Serial1.println("$PCAS04,3*1A"); // GPS + BDS
  delay(100);
  Serial1.println("$PCAS11,3*1E"); //automotive mode
  delay(100);
  Serial1.println("$PCAS03,1,0,0,0,1,0,0,,,,,,,*32"); //only GGA+RMC output
  delay(100);
  Serial1.println("$PCAS02,100*1E"); //10Hz update rate
  delay(100);
  Serial1.println("$PCAS01,5*19"); //baud -> 115200 (module switches now)
  delay(200);
}

//Append NMEA XOR checksum (*HH) if the sentence has $ and no checksum yet.
String applyNmeaChecksum(String s) {
  s.trim();
  if (s.length() == 0) return s;
  if (s.charAt(0) == '$' && s.indexOf('*') < 0) {
    uint8_t cs = 0;
    for (unsigned i = 1; i < s.length(); i++) {
      cs ^= (uint8_t)s.charAt(i);
    }
    char hex[5];
    snprintf(hex, sizeof(hex), "*%02X", cs);
    s += hex;
  }
  return s;
}

void flushGpsCmd() {
  if (!gpsCmdPending) return;
  Serial1.println(gpsCmdBuf);
  logPrint(String("GPS cmd sent: ") + gpsCmdBuf);
  gpsCmdPending = false;
}

//Detects current module state and gets it (and our UART) onto 115200/10Hz/GPS+BDS.
void setupGPS() {
  //Assume normal operating state first: 115200
  Serial1.begin(115200, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  delay(50);
  Serial1.flush();
  while (Serial1.available()) { Serial1.read(); } //clear any boot garbage
  if (gpsBaudIsValid(1500)) {
    logPrint("GPS: already running at 115200, skipping reconfigure");
    return;
  }

  //Fell back to factory default 9600 (e.g. battery-backed RAM lost after low VBAT)
  Serial1.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  delay(50);
  Serial1.flush();
  while (Serial1.available()) { Serial1.read(); }
  if (gpsBaudIsValid(1500)) {
    logPrint("GPS: found at 9600 (default), sending reconfigure...");
    sendGPSConfig();
    Serial1.begin(115200, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    delay(100);
    Serial1.println("$PCAS00*01");  // save to flash
    delay(200);
    logPrint("GPS: reconfigured and switched to 115200");
    return;
  }

  //Neither responded (module still booting / not connected) - default to 115200
  logPrint("GPS: no response at 115200 or 9600, defaulting to 115200");
  Serial1.begin(115200, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
}

//RGB stuff
uint16_t hsvToRgb(uint8_t hue) {
    float r, g, b;
    float h = hue / 255.0 * 360.0;
    int i = h / 60;
    float f = (h / 60) - i;
    float q = 1 - f, t = f;
    switch (i % 6) {
      case 0: r = 1; g = t; b = 0; break;
      case 1: r = q; g = 1; b = 0; break;
      case 2: r = 0; g = 1; b = t; break;
      case 3: r = 0; g = q; b = 1; break;
      case 4: r = t; g = 0; b = 1; break;
      default: r = 1; g = 0; b = q; break;
    }
    return tft.color565(r * 255, g * 255, b * 255);
}
uint8_t hue = 0;

String formatDragMs(unsigned long ms) {
  if (ms == 0) {
    return "None";
  }
  unsigned long seconds = ms / 1000;
  int decimal = (ms % 1000) / 10;
  char buf[16];
  snprintf(buf, sizeof(buf), "%lu.%02ds", seconds, decimal);
  return String(buf);
}

String getStringTime() {
  return formatDragMs(dragTime);
}

// ----- Ride logger -----
String ridePath(uint16_t id) {
  char buf[20];
  snprintf(buf, sizeof(buf), "/r/%04u.bin", id);
  return String(buf);
}

size_t totalRideBytes() {
  size_t total = 0;
  fs::File root = LittleFS.open("/r");
  if (!root || !root.isDirectory()) {
    return 0;
  }
  fs::File f = root.openNextFile();
  while (f) {
    if (!f.isDirectory()) {
      total += f.size();
    }
    f = root.openNextFile();
  }
  return total;
}

bool deleteOldestRide() {
  int oldest = -1;
  fs::File root = LittleFS.open("/r");
  if (!root || !root.isDirectory()) {
    return false;
  }
  fs::File f = root.openNextFile();
  while (f) {
    if (!f.isDirectory()) {
      String name = f.name();
      int slash = name.lastIndexOf('/');
      if (slash >= 0) {
        name = name.substring(slash + 1);
      }
      int id = name.toInt();
      if (id > 0 && id != (int)currentRideId && (oldest < 0 || id < oldest)) {
        oldest = id;
      }
    }
    f = root.openNextFile();
  }
  if (oldest < 0) {
    return false;
  }
  String path = ridePath((uint16_t)oldest);
  if (LittleFS.remove(path)) {
    logPrint("Ride logger: deleted oldest " + path);
    return true;
  }
  return false;
}

void enforceRideBudget(size_t extraBytes) {
  while (totalRideBytes() + extraBytes > RIDE_BUDGET_BYTES) {
    if (!deleteOldestRide()) {
      break;
    }
  }
}

void flushLog() {
  if (!rideLogging || rideBufCount == 0 || !rideFile) {
    return;
  }
  size_t bytes = rideBufCount * sizeof(LogSample);
  enforceRideBudget(bytes);
  if (totalRideBytes() + bytes > RIDE_BUDGET_BYTES) {
    logPrint("Ride logger: budget full, dropping samples");
    rideBufCount = 0;
    return;
  }
  size_t written = rideFile.write((uint8_t *)rideBuf, bytes);
  rideFile.flush();
  if (written != bytes) {
    logPrint("Ride logger: short write");
  }
  rideBufCount = 0;
}

void logSample() {
  if (!rideLogging) {
    return;
  }
  LogSample s;
  float pressBar = usePSI ? (pressVal / 14.5038f) : pressVal;
  long tempC = useImperial ? (long)round((tempVal - 32) * 5.0 / 9.0) : tempVal;
  long speedKmh = (speedVal < 0) ? -1 : (useImperial ? (long)round(speedVal * 1.60934) : speedVal);
  s.press_x100 = (int16_t)round(pressBar * 100.0f);
  s.temp_c = (int16_t)tempC;
  s.speed_kmh = (int16_t)speedKmh;
  rideBuf[rideBufCount++] = s;
  if (rideBufCount >= RIDE_BUF_SAMPLES) {
    flushLog();
  }
}

void setupLogger() {
  if (!LittleFS.begin(true)) {
    logPrint("LittleFS mount failed");
    rideLogging = false;
    return;
  }
  if (!LittleFS.exists("/r")) {
    LittleFS.mkdir("/r");
  }
  if (!LittleFS.exists("/index.html")) {
    logPrint("WARNING: /index.html missing — run: pio run -t uploadfs");
  }
  if (!LittleFS.exists("/live.html")) {
    logPrint("WARNING: /live.html missing — run: pio run -t uploadfs");
  }

  preferences.begin("settings", false);
  currentRideId = preferences.getUShort("rideSeq", 0) + 1;
  if (currentRideId == 0) {
    currentRideId = 1;
  }
  preferences.putUShort("rideSeq", currentRideId);
  preferences.end();

  String path = ridePath(currentRideId);
  enforceRideBudget(0);
  rideFile = LittleFS.open(path, "a");
  if (!rideFile) {
    logPrint("Ride logger: failed to open " + path);
    rideLogging = false;
    return;
  }
  rideBufCount = 0;
  rideLogging = true;
  logPrint("Ride logger: started " + path);
}

void showDragOverlay() {
  if (!tftEnabled) {
    return;
  }
  tft.fillScreen(TFT_BLACK);
  tft.setFreeFont(FSS9);
  tft.setTextPadding(0);
  drawCenterText(120, 40, 1, TFT_WHITE, TFT_BLACK, useImperial ? "0-60 mph" : "0-100 km/h");
  if (dragShowNewBest) {
    drawCenterText(120, 70, 1, TFT_GREEN, TFT_BLACK, "NEW BEST!");
  }
  drawCenterText(120, 110, 1, TFT_LIGHTGREY, TFT_BLACK, "This run");
  tft.setFreeFont(FSSB24);
  drawCenterText(120, 145, 1, TFT_WHITE, TFT_BLACK, formatDragMs(dragShowCurrent));
  tft.setFreeFont(FSS9);
  drawCenterText(120, 185, 1, TFT_LIGHTGREY, TFT_BLACK, "Best: " + formatDragMs(dragShowBest));
}

void clearDragOverlayAndResume() {
  dragShowUntil = 0;
  if (!tftEnabled) {
    invalidateGaugeCaches();
    return;
  }
  tft.fillScreen(TFT_BLACK);
  drawUI();
  invalidateGaugeCaches();
}

// ----- Display draw stuff -----
//Draw test with center alignment
void drawCenterText(int centerX, int centerY, int textSize, uint16_t fColor, uint16_t bColor, String text) {
  tft.setTextSize(textSize);
  tft.setTextColor(fColor, bColor);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(text, centerX, centerY);
}

//Draw test with right alignment
void drawRFixText(int rightX, int centerY, int textSize, uint16_t fColor, uint16_t bColor, String text) {
  tft.setTextSize(textSize);
  tft.setTextColor(fColor, bColor);
  tft.setTextDatum(MR_DATUM);
  tft.drawString(text, rightX, centerY);
}

void setOutputPress(bool val) { //true to ground with invert off
  if (lastOPval != val) {
    if(val) {
      if(invertOutput) {
        digitalWrite(pressureOutput, LOW);
      } else {
        digitalWrite(pressureOutput, HIGH);
      }
    } else {
      if(invertOutput) {
        digitalWrite(pressureOutput, HIGH);
      } else {
        digitalWrite(pressureOutput, LOW);
      }
    }
    lastOPval = val;
  }
}

// Alarm IO when TFT draws are skipped (display off / drag overlay)
void updateAlarmOutputs() {
  bool tempAlarm = tempVal > alarmTemp;
  bool pressAlarm = pressVal < alarmPress;
  setOutputPress(pressAlarm);
  static unsigned long lastBuzzSec = 0;
  unsigned long sec = millis() / 1000;
  if ((tempAlarm || pressAlarm) && buzzerEna && millis() > 10000 && (sec % 2) == 0 && lastBuzzSec != sec) {
    lastBuzzSec = sec;
    tone(buzzerOutput, 4000, 1000);
  }
}

//Draw speed value to display
void drawSpeed(long val) {
  if(lastSpeed != val) {
    tft.setFreeFont(FSSB24);
    tft.setTextPadding(80);
    if(val>=0) {
      drawRFixText(100, 170, 1, TFT_WHITE, TFT_BLACK, String(val));
    } else {
      drawRFixText(100, 170, 1, TFT_WHITE, TFT_BLACK, "###");
    }
  }
  lastSpeed = val;
}

//Draw temperature value to display
void drawTemp(long val, bool imper) {
  if(val > alarmTemp) {
    if((long)(millis()/1000)%2 == 0) { //Blink every other second red
      if(colorTemp != TFT_RED) {
        tft.fillRect(0, 16, 120, 104, TFT_RED);
        tft.setFreeFont(FSS9);
        tft.setTextPadding(0);
        if(imper) {
          drawCenterText(90, 108, 1, TFT_LIGHTGREY, TFT_RED, "*F");
        } else {
          drawCenterText(90, 108, 1, TFT_LIGHTGREY, TFT_RED, "*C");
        }
        drawCenterText(90, 22, 1, TFT_WHITE, TFT_RED, "Temp");
        colorTemp = TFT_RED;
        if(buzzerEna && millis()>10000) {
          tone(buzzerOutput,4000,1000);
        }
        lastTemp = -1;
      }
      if(lastTemp != val) {
        tft.setFreeFont(FSSB24);
        tft.setTextPadding(80);
        drawRFixText(100, 70, 1, TFT_WHITE, TFT_RED, String(val));
      }
    } else {
      if(colorTemp != TFT_WHITE) {
        tft.fillRect(0, 16, 120, 104, TFT_BLACK);
        tft.setFreeFont(FSS9);
        tft.setTextPadding(0);
        if(imper) {
          drawCenterText(90, 108, 1, TFT_LIGHTGREY, TFT_BLACK, "*F");
        } else {
          drawCenterText(90, 108, 1, TFT_LIGHTGREY, TFT_BLACK, "*C");
        }
        drawCenterText(90, 22, 1, TFT_WHITE, TFT_BLACK, "Temp");
        colorTemp = TFT_WHITE;
        lastTemp = -1;
      }
      if(lastTemp != val) {
        tft.setFreeFont(FSSB24);
        tft.setTextPadding(80);
        drawRFixText(100, 70, 1, TFT_WHITE, TFT_BLACK, String(val));
      }
    }
  } else {
    if(colorTemp != TFT_WHITE) {
      tft.fillRect(0, 16, 120, 104, TFT_BLACK);
      tft.setFreeFont(FSS9);
      tft.setTextPadding(0);
      if(imper) {
        drawCenterText(90, 108, 1, TFT_LIGHTGREY, TFT_BLACK, "*F");
      } else {
        drawCenterText(90, 108, 1, TFT_LIGHTGREY, TFT_BLACK, "*C");
      }
      drawCenterText(90, 22, 1, TFT_WHITE, TFT_BLACK, "Temp");
      colorTemp = TFT_WHITE;
    }
    if(lastTemp != val) {
      tft.setFreeFont(FSSB24);
      tft.setTextPadding(80);
      drawRFixText(100, 70, 1, TFT_WHITE, TFT_BLACK, String(val));
    }
  }
  lastTemp = val;
}

//Draw pressure value to display
void drawPress(float val, bool PSI) {
  if(val < alarmPress) {
    if((long)(millis()/1000)%2 == 0) { //Blink every other second red
      if(colorPress != TFT_RED) {
        tft.fillRect(121, 16, 119, 104, TFT_RED);
        tft.setFreeFont(FSS9);
        tft.setTextPadding(0);
        if(PSI) {
          drawCenterText(147, 108, 1, TFT_LIGHTGREY, TFT_RED, "PSI");
        } else {
          drawCenterText(147, 108, 1, TFT_LIGHTGREY, TFT_RED, "bar");
        }
        drawCenterText(149, 23, 1, TFT_WHITE, TFT_RED, "Press");
        colorPress = TFT_RED;
        if(buzzerEna && millis()>10000) {
          tone(buzzerOutput,4000,1000);
        }
        lastPress = -1;
      }
      if(lastPress != val) {
        tft.setFreeFont(FSSB24);
        tft.setTextPadding(80);
        drawCenterText(167, 70, 1, TFT_WHITE, TFT_RED, ((PSI)?String(val,0):String(val,1)));
        setOutputPress(true);
      }
    } else {
      if(colorPress != TFT_WHITE) {
        tft.fillRect(121, 16, 119, 104, TFT_BLACK);
        tft.setFreeFont(FSS9);
        tft.setTextPadding(0);
        if(PSI) {
          drawCenterText(147, 108, 1, TFT_LIGHTGREY, TFT_BLACK, "PSI");
        } else {
          drawCenterText(147, 108, 1, TFT_LIGHTGREY, TFT_BLACK, "bar");
        }
        drawCenterText(149, 23, 1, TFT_WHITE, TFT_BLACK, "Press");
        colorPress = TFT_WHITE;
        lastPress = -1;
      }
      if(lastPress != val) {
        tft.setFreeFont(FSSB24);
        tft.setTextPadding(80);
        drawCenterText(167, 70, 1, TFT_WHITE, TFT_BLACK, ((PSI)?String(val,0):String(val,1)));
        setOutputPress(true);
      }
    }
  } else {
    if(colorPress != TFT_WHITE) {
      tft.fillRect(121, 16, 119, 104, TFT_BLACK);
      tft.setFreeFont(FSS9);
      tft.setTextPadding(0);
      if(PSI) {
        drawCenterText(147, 108, 1, TFT_LIGHTGREY, TFT_BLACK, "PSI");
      } else {
        drawCenterText(147, 108, 1, TFT_LIGHTGREY, TFT_BLACK, "bar");
      }
      drawCenterText(149, 23, 1, TFT_WHITE, TFT_BLACK, "Press");
      colorPress = TFT_WHITE;
    }
    if(lastPress != val) {
      tft.setFreeFont(FSSB24);
      tft.setTextPadding(80);
      drawCenterText(167, 70, 1, TFT_WHITE, TFT_BLACK, ((PSI)?String(val,0):String(val,1)));
      setOutputPress(false);
    }
  }
  lastPress = val;
}

//Draw G-force GUI to display
void drawG(float fG, float sG) {
  tft.fillCircle(lastDot[0],lastDot[1], 5, TFT_BLACK);
  tft.drawCircle(175, 175, 30, TFT_WHITE);
  tft.drawCircle(175, 175, 16, TFT_WHITE);
  lastDot[0] = 175+mapfloat(sG, -1.0, 1.0, -30, 30);
  lastDot[1] = 175+mapfloat(fG, -1.0, 1.0, -30, 30);
  tft.fillCircle(lastDot[0], lastDot[1], 5, TFT_RED);
}

//Hold the nearest whole degree when the reading sits on a boundary
long stableDisplayTemp(float raw, bool imper) {
  const float snap = 0.20f;
  const float release = 0.35f;
  static bool lastImper = false;
  static bool snapped = false;
  static long held = 0;

  if (imper != lastImper) {
    snapped = false;
    lastImper = imper;
  }
  if (isnan(raw)) {
    return 0;
  }

  long nearest = (long)(raw + (raw >= 0.0f ? 0.5f : -0.5f));
  float dist = raw - (float)nearest;
  if (dist < 0.0f) {
    dist = -dist;
  }

  if (dist <= snap) {
    held = nearest;
    snapped = true;
    return held;
  }
  if (snapped && nearest == held && dist < release) {
    return held;
  }
  snapped = false;
  return (long)raw;
}

// ----- Combined sensors funcs -----
// ----- Temperature Sensor on ADS1115 Channel 0 -----
long getTemp(bool imper) {
  float sensorResistance = pullupResistor / (supplyVoltage / ads.computeVolts(ads.readADC_SingleEnded(0)) - 1);
  //Interpolate & return temperature from the resistance value
  float sensorTemperature = interpolateTemperature(sensorResistance);
  if(imper) {
    sensorTemperature = (sensorTemperature * 9.0f / 5.0f) + 32.0f;
  }
  return stableDisplayTemp(sensorTemperature, imper);
}

//Fast average of oil-pressure ripple (~0.4s).
float smoothPressBar(float sample) {
  static float avg = NAN;
  const float alpha = 0.25f;
  if (isnan(sample)) {
    return isnan(avg) ? 0.0f : avg;
  }
  if (isnan(avg)) {
    avg = sample;
  } else {
    avg += alpha * (sample - avg);
  }
  return avg;
}

float stableDisplayPress(float raw, float step) {
  static float held = NAN;
  static float lastStep = 0;
  if (!(step > 0.0f) || isnan(raw)) {
    return 0;
  }
  if (lastStep != step || isnan(held)) {
    lastStep = step;
    held = roundf(raw / step) * step;
    return held;
  }
  if (raw >= held + step * 0.6f || raw <= held - step * 0.6f) {
    held = roundf(raw / step) * step;
  }
  return held;
}

// ----- Pressure Sensor on ADS1115 Channel 1 -----
float getPress(bool PSI) {
  float volts = ads.computeVolts(ads.readADC_SingleEnded(1));
  float pressure_bar = (volts - PRESS_OFFSET_V) / (pressSensMvPerBar * 0.001f);
  pressure_bar = smoothPressBar(pressure_bar);
  if (PSI) {
    return stableDisplayPress(pressure_bar * 14.5038f, 1.0f);
  }
  return stableDisplayPress(pressure_bar, 0.1f);
}

// ----- GPS Speed -----
long getSpeed(bool imper) {
  if(gpsReady) {
    if(imper) {
      return (long)gps.speed.mph();
    } else {
      return (long)gps.speed.kmph();
    }
  } else {
    return -1;
  }
}

void saveSettings() {
  preferences.begin("settings", false);
  preferences.putInt("aTemp",alarmTemp);
  preferences.putFloat("aPress",alarmPress);
  preferences.putFloat("pSens",pressSensMvPerBar);
  preferences.putInt("tSens",tempSensType);
  preferences.putBool("uImp",useImperial);
  preferences.putBool("uPSI",usePSI);
  preferences.putBool("invrt",invertOutput);
  preferences.putBool("eBuzz",buzzerEna);
  preferences.putBool("eDrag",dragEna);
  preferences.putBool("tftOn",tftEnabled);
  preferences.putUChar("tftRot", tftRotation);
  preferences.putInt("bright",bright);
  preferences.putULong("dragTime",dragTime);
  preferences.end();
}

String settingsToJson() {
  String j = "{";
  j += "\"aTemp\":" + String(alarmTemp) + ",";
  j += "\"aPress\":" + String(alarmPress, 1) + ",";
  j += "\"pSens\":" + String(pressSensMvPerBar, 2) + ",";
  j += "\"tSens\":" + String(tempSensType) + ",";
  j += "\"uImp\":" + String(useImperial ? "true" : "false") + ",";
  j += "\"uPSI\":" + String(usePSI ? "true" : "false") + ",";
  j += "\"invrt\":" + String(invertOutput ? "true" : "false") + ",";
  j += "\"eBuzz\":" + String(buzzerEna ? "true" : "false") + ",";
  j += "\"eDrag\":" + String(dragEna ? "true" : "false") + ",";
  j += "\"tftOn\":" + String(tftEnabled ? "true" : "false") + ",";
  j += "\"tftRot\":" + String(tftRotation) + ",";
  j += "\"bright\":" + String(bright) + ",";
  j += "\"dragTime\":" + String(dragTime);
  j += "}";
  return j;
}

String liveToJson() {
  bool tempAlarm = tempVal > alarmTemp;
  bool pressAlarm = pressVal < alarmPress;
  bool dragShow = dragShowUntil != 0;
  String j = "{";
  j += "\"temp\":" + String(tempVal) + ",";
  if (usePSI) {
    j += "\"press\":" + String(pressVal, 0) + ",";
  } else {
    j += "\"press\":" + String(pressVal, 1) + ",";
  }
  j += "\"speed\":" + String(speedVal) + ",";
  j += "\"gpsOk\":" + String(gpsReady ? "true" : "false") + ",";
  j += "\"fG\":" + String(fG, 3) + ",";
  j += "\"sG\":" + String(sG, 3) + ",";
  j += "\"aTemp\":" + String(alarmTemp) + ",";
  j += "\"aPress\":" + String(alarmPress, 1) + ",";
  j += "\"uImp\":" + String(useImperial ? "true" : "false") + ",";
  j += "\"uPSI\":" + String(usePSI ? "true" : "false") + ",";
  j += "\"tempAlarm\":" + String(tempAlarm ? "true" : "false") + ",";
  j += "\"pressAlarm\":" + String(pressAlarm ? "true" : "false") + ",";
  j += "\"drag\":{";
  j += "\"show\":" + String(dragShow ? "true" : "false") + ",";
  j += "\"title\":\"" + String(useImperial ? "0-60 mph" : "0-100 km/h") + "\",";
  j += "\"currentMs\":" + String(dragShowCurrent) + ",";
  j += "\"bestMs\":" + String(dragShowBest) + ",";
  j += "\"newBest\":" + String(dragShowNewBest ? "true" : "false");
  j += "}";
  j += "}";
  return j;
}

String ridesToJson() {
  String j = "[";
  bool first = true;
  fs::File root = LittleFS.open("/r");
  if (root && root.isDirectory()) {
    fs::File f = root.openNextFile();
    while (f) {
      if (!f.isDirectory()) {
        String name = f.name();
        int slash = name.lastIndexOf('/');
        if (slash >= 0) {
          name = name.substring(slash + 1);
        }
        int id = name.toInt();
        size_t bytes = f.size();
        size_t samples = bytes / sizeof(LogSample);
        float durationSec = samples * (LOG_SAMPLE_MS / 1000.0f);
        if (!first) {
          j += ",";
        }
        first = false;
        j += "{\"id\":" + String(id);
        j += ",\"samples\":" + String(samples);
        j += ",\"durationSec\":" + String(durationSec, 1);
        j += ",\"bytes\":" + String(bytes);
        j += ",\"current\":" + String(id == (int)currentRideId ? "true" : "false");
        j += "}";
      }
      f = root.openNextFile();
    }
  }
  j += "]";
  return j;
}

void setupWebServer() {
  logBuffer = (char*)malloc(LOG_BUFFER_SIZE + 1);
  if (logBuffer) {
    logBuffer[0] = '\0';
    logIndex = 0;
  }

  WiFi.mode(WIFI_AP);
  WiFi.softAP(otaSSID, otaPassword);
  logPrint("WiFi AP started: " + String(otaSSID) + " @ " + WiFi.softAPIP().toString());

  ws.onEvent([](AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
    if (type == WS_EVT_CONNECT) {
      client->text(liveToJson());
    } else if (type == WS_EVT_DISCONNECT) { }
  });
  server.addHandler(&ws);

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(LittleFS, "/index.html", "text/html");
  });

  server.on("/live", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(LittleFS, "/live.html", "text/html");
  });

  server.on("/log", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(200, "text/plain", logBuffer ? logBuffer : "(log buffer not allocated)");
  });

  server.on("/api/settings", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(200, "application/json", settingsToJson());
  });

  server.on("/api/live", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(200, "application/json", liveToJson());
  });

  server.on("/api/settings", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (request->hasParam("aTemp", true))
      alarmTemp = request->getParam("aTemp", true)->value().toInt();
    if (request->hasParam("aPress", true))
      alarmPress = request->getParam("aPress", true)->value().toFloat();
    if (request->hasParam("pSens", true)) {
      float mv = request->getParam("pSens", true)->value().toFloat();
      if (mv >= 1.0f && mv <= 1000.0f) {
        pressSensMvPerBar = mv;
      }
    }
    if (request->hasParam("tSens", true)) {
      int ts = request->getParam("tSens", true)->value().toInt();
      if (ts == 0 || ts == 1) {
        tempSensType = ts;
      }
    }
    if (request->hasParam("uImp", true))
      useImperial = request->getParam("uImp", true)->value() == "1" || request->getParam("uImp", true)->value() == "true";
    if (request->hasParam("uPSI", true))
      usePSI = request->getParam("uPSI", true)->value() == "1" || request->getParam("uPSI", true)->value() == "true";
    if (request->hasParam("invrt", true))
      invertOutput = request->getParam("invrt", true)->value() == "1" || request->getParam("invrt", true)->value() == "true";
    if (request->hasParam("eBuzz", true))
      buzzerEna = request->getParam("eBuzz", true)->value() == "1" || request->getParam("eBuzz", true)->value() == "true";
    if (request->hasParam("eDrag", true))
      dragEna = request->getParam("eDrag", true)->value() == "1" || request->getParam("eDrag", true)->value() == "true";
    if (request->hasParam("tftOn", true)) {
      bool next = request->getParam("tftOn", true)->value() == "1" || request->getParam("tftOn", true)->value() == "true";
      if (next != tftEnabled) {
        tftEnabled = next;
        tftPowerPending = true;
      }
    }
    if (request->hasParam("tftRot", true)) {
      int rot = request->getParam("tftRot", true)->value().toInt();
      if (rot >= 0 && rot <= 3 && (uint8_t)rot != tftRotation) {
        tftRotation = (uint8_t)rot;
        tftPowerPending = true;
      }
    }
    if (request->hasParam("bright", true)) {
      bright = constrain(request->getParam("bright", true)->value().toInt(), 2, 100);
      if (tftEnabled) {
        tftPowerPending = true;
      }
    }
    saveSettings();
    request->send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/api/gps", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (!request->hasParam("cmd", true)) {
      request->send(400, "application/json", "{\"ok\":false,\"error\":\"missing cmd\"}");
      return;
    }
    if (gpsCmdPending) {
      request->send(409, "application/json", "{\"ok\":false,\"error\":\"busy\"}");
      return;
    }
    String cmd = applyNmeaChecksum(request->getParam("cmd", true)->value());
    if (cmd.length() == 0) {
      request->send(400, "application/json", "{\"ok\":false,\"error\":\"empty cmd\"}");
      return;
    }
    if (cmd.length() >= GPS_CMD_MAX) {
      request->send(400, "application/json", "{\"ok\":false,\"error\":\"cmd too long\"}");
      return;
    }
    for (unsigned i = 0; i < cmd.length(); i++) {
      char c = cmd.charAt(i);
      if (c < 32 || c > 126 || c == '"' || c == '\\') {
        request->send(400, "application/json", "{\"ok\":false,\"error\":\"invalid chars\"}");
        return;
      }
    }
    strncpy(gpsCmdBuf, cmd.c_str(), GPS_CMD_MAX - 1);
    gpsCmdBuf[GPS_CMD_MAX - 1] = '\0';
    gpsCmdPending = true;
    request->send(200, "application/json", "{\"ok\":true,\"sent\":\"" + cmd + "\"}");
  });

  server.on("/api/rides", HTTP_GET, [](AsyncWebServerRequest *request) {
    flushLog();
    request->send(200, "application/json", ridesToJson());
  });

  server.on("/api/ride", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (!request->hasParam("id")) {
      request->send(400, "text/plain", "missing id");
      return;
    }
    uint16_t id = (uint16_t)request->getParam("id")->value().toInt();
    bool reopen = false;
    if (id == currentRideId) {
      flushLog();
      if (rideFile) {
        rideFile.close();
        reopen = true;
      }
    }
    String path = ridePath(id);
    if (!LittleFS.exists(path)) {
      if (reopen) {
        rideFile = LittleFS.open(ridePath(currentRideId), "a");
      }
      request->send(404, "text/plain", "ride not found");
      return;
    }
    request->send(LittleFS, path, "application/octet-stream");
    if (reopen) {
      rideFile = LittleFS.open(ridePath(currentRideId), "a");
      if (!rideFile) {
        rideLogging = false;
        logPrint("Ride logger: failed to reopen after download");
      }
    }
  });

  server.on("/api/gcal", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(200, "application/json", gCalToJson());
  });

  server.on("/api/gcal", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (!request->hasParam("action", true)) {
      request->send(400, "application/json", "{\"ok\":false,\"error\":\"missing action\"}");
      return;
    }
    String action = request->getParam("action", true)->value();
    if (action == "start") gCalCmd = 1;
    else if (action == "cancel") gCalCmd = 2;
    else if (action == "clear") gCalCmd = 3;
    else {
      request->send(400, "application/json", "{\"ok\":false,\"error\":\"bad action\"}");
      return;
    }
    request->send(200, "application/json", "{\"ok\":true}");
  });

  ElegantOTA.begin(&server); //adds the /update page
  server.begin();
  logPrint("Web server + OTA ready");
}

void drawUI() {
  tft.fillScreen(TFT_BLACK);
  tft.setFreeFont(FSS9);
  tft.setTextPadding(0);
  drawCenterText(118, 7, 1, TFT_WHITE, TFT_BLACK, "OIL");
  if(useImperial) {
    drawCenterText(90, 130, 1, TFT_LIGHTGREY, TFT_BLACK, "mph");
  } else {
    drawCenterText(90, 130, 1, TFT_LIGHTGREY, TFT_BLACK, "km/h");
  }
  drawCenterText(145, 130, 1, TFT_LIGHTGREY, TFT_BLACK, "G");
  drawCenterText(96, 224, 1, TFT_WHITE, TFT_BLACK, "GPS");
  drawCenterText(144, 224, 1, TFT_WHITE, TFT_BLACK, "Gyro");
}

bool gCalBusy() {
  return gCalState != GCAL_IDLE;
}

void showGCalScreen() {
  if (!tftEnabled) return;
  tft.fillScreen(TFT_BLACK);
  tft.setFreeFont(FSS9);
  tft.setTextPadding(0);
  drawCenterText(120, 100, 1, TFT_WHITE, TFT_BLACK, "G calibration");
  drawCenterText(120, 140, 1, TFT_WHITE, TFT_BLACK, gCalMsg);
}

void restoreGaugeFace() {
  if (!tftEnabled) return;
  if (dragShowUntil != 0 && (long)(millis() - dragShowUntil) < 0) {
    showDragOverlay();
  } else {
    tft.fillScreen(TFT_BLACK);
    drawUI();
    invalidateGaugeCaches();
  }
}

static float gDot(GVec a, GVec b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

static float gLen(GVec a) {
  return sqrtf(gDot(a, a));
}

static GVec gNorm(GVec a) {
  float n = gLen(a);
  if (n < 1e-4f) return {0, 0, 0};
  return {a.x / n, a.y / n, a.z / n};
}

static GVec gCross(GVec a, GVec b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

static GVec gRemoveUp(GVec a) {
  float d = gDot(a, gHat);
  return {a.x - gHat.x * d, a.y - gHat.y * d, a.z - gHat.z * d};
}

static bool gCalVectorsOk() {
  if (fabsf(gLen(gHat) - 1.0f) > 0.2f) return false;
  if (fabsf(gLen(fwdHat) - 1.0f) > 0.2f) return false;
  if (fabsf(gDot(gHat, fwdHat)) > 0.5f) return false;
  return true;
}

void loadGCal() {
  preferences.begin("settings", true);
  gCalValid = preferences.getBool("gCal", false);
  gHat.x = preferences.getFloat("gGx", 0);
  gHat.y = preferences.getFloat("gGy", 0);
  gHat.z = preferences.getFloat("gGz", 1);
  fwdHat.x = preferences.getFloat("gFx", 0);
  fwdHat.y = preferences.getFloat("gFy", 0);
  fwdHat.z = preferences.getFloat("gFz", 1);
  preferences.end();
  if (!gCalValid || !gCalVectorsOk()) {
    gCalValid = false;
  }
  gCalMsg = gCalValid ? "Calibrated" : "Not calibrated";
}

void saveGCal() {
  preferences.begin("settings", false);
  preferences.putBool("gCal", gCalValid);
  preferences.putFloat("gGx", gHat.x);
  preferences.putFloat("gGy", gHat.y);
  preferences.putFloat("gGz", gHat.z);
  preferences.putFloat("gFx", fwdHat.x);
  preferences.putFloat("gFy", fwdHat.y);
  preferences.putFloat("gFz", fwdHat.z);
  preferences.end();
}

void applyCalibratedG(float ax, float ay, float az) {
  if (!gCalValid) {
    fG = az;
    sG = ax;
    return;
  }
  GVec h = gRemoveUp({ax, ay, az});
  GVec right = gCross(gHat, fwdHat);
  if (gLen(right) < 0.5f) {
    fG = az;
    sG = ax;
    return;
  }
  right = gNorm(right);
  fG = gDot(h, fwdHat);
  sG = gDot(h, right);
}

static const char *gCalStateName() {
  switch (gCalState) {
    case GCAL_STILL: return "still";
    case GCAL_ACCEL: return "accel";
    case GCAL_DONE: return "done";
    case GCAL_FAIL: return "fail";
    default: return "idle";
  }
}

String gCalToJson() {
  String j = "{";
  j += "\"state\":\"" + String(gCalStateName()) + "\",";
  j += "\"msg\":\"" + String(gCalMsg) + "\",";
  j += "\"valid\":" + String(gCalValid ? "true" : "false");
  j += "}";
  return j;
}

static GVec gStillSum, gStillMin, gStillMax;
static int gStillCount = 0;
static GVec gAccelSum;
static int gAccelCount = 0;
static unsigned long gCalDeadline = 0;
static unsigned long gCalHoldUntil = 0;

static void gCalResetStill() {
  gStillSum = {0, 0, 0};
  gStillCount = 0;
  gStillMin = {99, 99, 99};
  gStillMax = {-99, -99, -99};
}

static void gCalBeginStill() {
  gCalState = GCAL_STILL;
  gCalMsg = "Hold still";
  gCalDeadline = millis() + 20000;
  gCalResetStill();
  if (tftEnabled) showGCalScreen();
}

static void gCalBeginAccel() {
  gCalState = GCAL_ACCEL;
  gCalMsg = "Accelerate straight";
  gCalDeadline = millis() + 30000;
  gAccelSum = {0, 0, 0};
  gAccelCount = 0;
  if (tftEnabled) showGCalScreen();
}

static void gCalFail(const char *msg) {
  gCalState = GCAL_FAIL;
  gCalMsg = msg;
  gCalHoldUntil = millis() + 2000;
  if (tftEnabled) showGCalScreen();
}

static void gCalSucceed() {
  GVec fwd = gNorm(gRemoveUp(gAccelSum));
  if (gLen(fwd) < 0.5f) {
    gCalFail("No clear acceleration");
    return;
  }
  fwdHat = fwd;
  gCalValid = true;
  saveGCal();
  gCalState = GCAL_DONE;
  gCalMsg = "Saved";
  gCalHoldUntil = millis() + 2000;
  if (tftEnabled) showGCalScreen();
}

static void gCalClear() {
  gCalValid = false;
  gCalState = GCAL_IDLE;
  gCalMsg = "Not calibrated";
  saveGCal();
  restoreGaugeFace();
}

static float gSpread() {
  float dx = gStillMax.x - gStillMin.x;
  float dy = gStillMax.y - gStillMin.y;
  float dz = gStillMax.z - gStillMin.z;
  float s = dx;
  if (dy > s) s = dy;
  if (dz > s) s = dz;
  return s;
}

static void gCalNoteStill(GVec a) {
  if (gStillCount == 0) {
    gStillMin = a;
    gStillMax = a;
  } else {
    if (a.x < gStillMin.x) gStillMin.x = a.x;
    if (a.y < gStillMin.y) gStillMin.y = a.y;
    if (a.z < gStillMin.z) gStillMin.z = a.z;
    if (a.x > gStillMax.x) gStillMax.x = a.x;
    if (a.y > gStillMax.y) gStillMax.y = a.y;
    if (a.z > gStillMax.z) gStillMax.z = a.z;
  }
  gStillSum.x += a.x;
  gStillSum.y += a.y;
  gStillSum.z += a.z;
  gStillCount++;
}

void serviceGCal(float ax, float ay, float az) {
  uint8_t cmd = gCalCmd;
  if (cmd) {
    gCalCmd = 0;
    if (cmd == 1) gCalBeginStill();
    else if (cmd == 2) {
      gCalState = GCAL_IDLE;
      gCalMsg = gCalValid ? "Calibrated" : "Not calibrated";
      restoreGaugeFace();
    } else if (cmd == 3) {
      gCalClear();
    }
  }

  if (gCalState == GCAL_DONE || gCalState == GCAL_FAIL) {
    if ((long)(millis() - gCalHoldUntil) >= 0) {
      gCalState = GCAL_IDLE;
      gCalMsg = gCalValid ? "Calibrated" : "Not calibrated";
      restoreGaugeFace();
    }
    return;
  }

  GVec a = {ax, ay, az};
  if (gCalState == GCAL_STILL) {
    float mag = gLen(a);
    if (mag < 0.80f || mag > 1.20f || (gStillCount > 0 && gSpread() > 0.15f)) {
      gCalResetStill();
    }
    if (mag >= 0.80f && mag <= 1.20f) {
      gCalNoteStill(a);
      if (gSpread() > 0.15f) {
        gCalResetStill();
      } else if (gStillCount >= 15) {
        gHat = gNorm({gStillSum.x / gStillCount, gStillSum.y / gStillCount, gStillSum.z / gStillCount});
        gCalBeginAccel();
      }
    }
    if (gCalState == GCAL_STILL && (long)(millis() - gCalDeadline) >= 0) {
      gCalFail("Car not still");
    }
  } else if (gCalState == GCAL_ACCEL) {
    GVec h = gRemoveUp(a);
    float hm = gLen(h);
    if (hm >= 0.20f) {
      if (gAccelCount == 0) {
        gAccelSum = h;
        gAccelCount = 1;
      } else {
        GVec dir = gNorm(h);
        GVec meanDir = gNorm(gAccelSum);
        if (gDot(dir, meanDir) < 0.866f) {
          gAccelSum = h;
          gAccelCount = 1;
        } else {
          gAccelSum.x += h.x;
          gAccelSum.y += h.y;
          gAccelSum.z += h.z;
          gAccelCount++;
        }
      }
      if (gAccelCount >= 8 && gLen(gAccelSum) / gAccelCount >= 0.20f) {
        gCalSucceed();
      }
    }
    if (gCalState == GCAL_ACCEL && (long)(millis() - gCalDeadline) >= 0) {
      gCalFail("No acceleration");
    }
  }
}

// ----- Setup&Loop -----
void setup() {
  //Init own IO
  pinMode(pressureOutput, OUTPUT);
  pinMode(buzzerOutput, OUTPUT);
  pinMode(settA, INPUT_PULLUP);
  pinMode(settB, INPUT_PULLUP);
  pinMode(BL_PIN, OUTPUT);
  //Init debug serial
  Serial.begin(115200);
  //Init WiFi AP + OTA update page + realtime log page (needs Serial for logPrint's debug echo)
  setupWebServer();
  //Load settings
  preferences.begin("settings", true); //preferences.putUInt("counter", counter);
  alarmTemp = preferences.getInt("aTemp",130);
  alarmPress = preferences.getFloat("aPress",1.0);
  pressSensMvPerBar = preferences.getFloat("pSens",400.0f);
  if (pressSensMvPerBar < 1.0f || pressSensMvPerBar > 1000.0f) {
    pressSensMvPerBar = 400.0f;
  }
  tempSensType = preferences.getInt("tSens",0);
  if (tempSensType != 0 && tempSensType != 1) {
    tempSensType = 0;
  }
  useImperial = preferences.getBool("uImp",false);
  usePSI = preferences.getBool("uPSI",false);
  invertOutput = preferences.getBool("invrt",false);
  buzzerEna = preferences.getBool("eBuzz",false);
  dragEna = preferences.getBool("eDrag",false);
  bright = preferences.getInt("bright",100);
  dragTime = preferences.getULong("dragTime",0);
  tftEnabled = preferences.getBool("tftOn", true);
  tftRotation = preferences.getUChar("tftRot", 0);
  if (tftRotation > 3) {
    tftRotation = 0;
  }
  preferences.end();
  loadGCal();
  //Mount LittleFS + open this boot's ride log
  setupLogger();
  //Brightness pin
  ledcAttach(BL_PIN, 25000, 8);
  //Init/configure gps
  setupGPS();
  //Init TFT
  tft.begin();
  applyTftPower();
  //Init ADC
  if (!ads.begin()) {
    logPrint("Failed to initialize ADS1115!");
    if (tftEnabled) {
      drawCenterText(120, 120, 1, TFT_WHITE, TFT_BLACK, "ADC ERROR");
    }
    while (1); //Halt if initialization fails
  } else {
    ads.setGain(GAIN_TWOTHIRDS);
    ads.setDataRate(RATE_ADS1115_860SPS);
    Wire.setClock(800000);
  }
  if(myIMU.begin()) {
    logPrint("[E] An Error has occurred while connecting to LSM!");
  }
  if (tftEnabled) {
    drawUI();
  }
  logupdate = millis();
  valupdate = millis();
}

void loop(void) {
  ElegantOTA.loop(); //services pending OTA update/reboot requests

  if (tftPowerPending) {
    tftPowerPending = false;
    applyTftPower();
  }

  flushGpsCmd();

  //Feed gps
  while(Serial1.available() > 0) {
    if(gps.encode(Serial1.read())) {
      if(!gps.location.isValid() || gps.location.age() > 2000 || gps.satellites.value() < 2) {
        gpsReady = false;
      } else {
        gpsReady = true;
      }
    }
  }

  // Clear drag overlay after 5s and resume gauges
  if (dragShowUntil != 0 && (long)(millis() - dragShowUntil) >= 0) {
    clearDragOverlayAndResume();
  }

  if(!gCalBusy() && gpsReady && dragEna && dragShowUntil == 0) {
    DnowSpeed = gps.speed.kmph();
    if(DlastSpeed < 2 && DnowSpeed >= 2 && dragStart == 0) {
      dragStart = millis();
    }
    if(dragStart != 0 && ((useImperial)?(DnowSpeed>=60):(DnowSpeed>=100))) {
      unsigned long currentDrag = millis()-dragStart;
      bool isNewBest = (dragTime == 0 || currentDrag < dragTime);
      if(isNewBest) {
        dragTime = (uint16_t)currentDrag;
        preferences.begin("settings", false);
        preferences.putULong("dragTime",dragTime);
        preferences.end();
      }
      dragShowCurrent = currentDrag;
      dragShowBest = dragTime;
      dragShowNewBest = isNewBest;
      dragShowUntil = millis() + 5000;
      showDragOverlay();
      dragStart = 0;
    }
    if (dragStart != 0 && (millis()-dragStart) > 30000) {
      dragStart = 0;
    }
    DlastSpeed = DnowSpeed;
  }

  //Update values every 100ms (skip gauge draws while drag result is on screen or TFT off)
  if((millis()-valupdate)>100) {
    tempVal = getTemp(useImperial);
    pressVal = getPress(usePSI);
    speedVal = getSpeed(useImperial);
    float ax = myIMU.readFloatAccelX();
    float ay = myIMU.readFloatAccelY();
    float az = myIMU.readFloatAccelZ();
    serviceGCal(ax, ay, az);
    applyCalibratedG(ax, ay, az);
    if (gCalBusy()) {
      updateAlarmOutputs();
    } else if (tftEnabled && dragShowUntil == 0) {
      drawG(fG,sG);
      drawTemp(tempVal,useImperial);
      drawPress(pressVal,usePSI);
      drawSpeed(speedVal);
      hue = (hue + 1) % 256;
      color = hsvToRgb(hue);
      tft.drawFastHLine(0, 120, 240, color);
      tft.drawFastVLine(120, 18, 222, color);
    } else if (!tftEnabled) {
      updateAlarmOutputs();
    }
    if (ws.count() > 0) {
      ws.textAll(liveToJson());
    }
    ws.cleanupClients();
    valupdate = millis();
  }

  //Log SI samples every 0.5s; flush buffer about every 8s
  if ((millis() - logupdate) >= LOG_SAMPLE_MS) {
    logSample();
    static uint8_t flushTicks = 0;
    if (++flushTicks >= 16) { // 16 * 0.5s = 8s
      flushLog();
      flushTicks = 0;
    }
    logupdate = millis();
  }

  //Settings menu
  if(digitalRead(settA) == LOW) { 
    bool loopVar = true, drawRun = true;
    unsigned long debounce = 0;
    int currentMenu = 0, textSide = 75, valueSide = 185, paddValue = 50, paddText = 142, downAmnt = 65;
    int calSel = 0; // row 8: 0 = G-Cali, 1 = Save
    // Draws "G-Cali   Save" row; sel marks the selected item (-1 none); saveLabel overrides "Save"
    auto drawCalSave = [&](int y, int sel, const char *saveLabel) {
      const int gap = 6;     // px between the two boxes: lower = closer
      const int margin = 4;  // spare px per box so old text is always fully erased
      int padL = tft.textWidth("> G-Cali <") + margin;
      int padR = tft.textWidth("> Save <") + margin;
      int left = 120 - (padL + gap + padR) / 2;  // centre the pair on the screen
      tft.setTextDatum(MC_DATUM);
      tft.setTextPadding(padL);
      tft.drawString(sel == 0 ? "> G-Cali <" : "G-Cali", left + padL / 2, y);
      tft.setTextPadding(padR);
      tft.drawString(saveLabel ? saveLabel : (sel == 1 ? "> Save <" : "Save"), left + padL + gap + padR / 2, y);
    };
    if (!tftEnabled) {
      TFT_SET_BL((uint8_t)bright); //temporarily light so menu is visible
    }
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setFreeFont(FSS9);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("Settings",120,20);
    if(useImperial) {
      tft.drawString("0-60mph: "+getStringTime(),120,40);
    } else {
      tft.drawString("0-100kph: "+getStringTime(),120,40);
    }
    while(digitalRead(settA) == LOW){delay(10);};
    while(loopVar) {
      if(currentMenu == 0) { //Temp alarm trigger point
        if(digitalRead(settB) == LOW) {
          debounce = millis();
          while(digitalRead(settB) == LOW) {
            if(millis()>debounce+1000) {
              alarmTemp++;
              if(useImperial) {
                if(alarmTemp > 300) {
                  alarmTemp = 80;
                }
              } else {
                if(alarmTemp > 150) {
                  alarmTemp = 80;
                }
              }
              tft.drawNumber(alarmTemp, valueSide, downAmnt+(17*currentMenu));
              delay(20);
            }
          }
          alarmTemp++;
          if(useImperial) {
            if(alarmTemp > 300) {
              alarmTemp = 80;
            }
          } else {
            if(alarmTemp > 150) {
              alarmTemp = 80;
            }
          }
          tft.drawNumber(alarmTemp, valueSide, downAmnt+(17*currentMenu));
          delay(10);
        }
        if(digitalRead(settA) == LOW || drawRun) {
          tft.setTextPadding(paddText);
          tft.drawString("Temp Alarm:", textSide, downAmnt+(17*(currentMenu)));
          currentMenu++;
          tft.drawString("> Press Alarm: <", textSide, downAmnt+(17*(currentMenu)));
          tft.setTextPadding(paddValue);
          tft.drawFloat(alarmPress, 1, valueSide, downAmnt+(17*(currentMenu)));
          while(digitalRead(settA) == LOW && !drawRun){delay(10);};
        }
      }
      if(currentMenu == 1) { //Press alarm trigger point
        if(digitalRead(settB) == LOW) {
          debounce = millis();
          while(digitalRead(settB) == LOW) {
            if(millis()>debounce+1000) {
              if(usePSI) {
                alarmPress+=1;
                if(alarmPress > 30) {
                  alarmPress = 0;
                }
              } else {
                alarmPress+=0.1;
                if(alarmPress > 3.0) {
                  alarmPress = 0.0;
                }
              }
              tft.drawFloat(alarmPress, 1, valueSide, downAmnt+(17*currentMenu));
              delay(20);
            }
          }
          if(usePSI) {
            alarmPress+=10;
            if(alarmPress > 300) {
              alarmPress = 0;
            }
          } else {
            alarmPress+=0.1;
            if(alarmPress > 3.0) {
              alarmPress = 0.0;
            }
          }
          tft.drawFloat(alarmPress, 1, valueSide, downAmnt+(17*currentMenu));
          delay(10);
        }
        if(digitalRead(settA) == LOW || drawRun) {
          tft.setTextPadding(paddText);
          tft.drawString("Press Alarm:", textSide, downAmnt+(17*(currentMenu)));
          currentMenu++;
          tft.drawString("> Use PSI: <", textSide, downAmnt+(17*(currentMenu)));
          tft.setTextPadding(paddValue);
          tft.drawString(((usePSI)?"True":"False"), valueSide, downAmnt+(17*(currentMenu)));
          while(digitalRead(settA) == LOW && !drawRun){delay(10);};
        }
      }
      if(currentMenu == 2) { //bar/PSI
        if(digitalRead(settB) == LOW) {
          usePSI = !usePSI;
          tft.drawString(((usePSI)?"True":"False"), valueSide, downAmnt+(17*currentMenu));
          while(digitalRead(settB) == LOW){delay(10);};
        }
        if(digitalRead(settA) == LOW || drawRun) {
          tft.setTextPadding(paddText);
          tft.drawString("Use PSI:", textSide, downAmnt+(17*(currentMenu)));
          currentMenu++;
          tft.drawString("> Use imperial: <", textSide, downAmnt+(17*(currentMenu)));
          tft.setTextPadding(paddValue);
          tft.drawString(((useImperial)?"True":"False"), valueSide, downAmnt+(17*(currentMenu)));
          while(digitalRead(settA) == LOW && !drawRun){delay(10);};
        }
      }
      if(currentMenu == 3) { //imperial/metric
        if(digitalRead(settB) == LOW) {
          useImperial = !useImperial;
          tft.drawString(((useImperial)?"True":"False"), valueSide, downAmnt+(17*currentMenu));
          while(digitalRead(settB) == LOW){delay(10);};
        }
        if(digitalRead(settA) == LOW || drawRun) {
          tft.setTextPadding(paddText);
          tft.drawString("Use imperial:", textSide, downAmnt+(17*(currentMenu)));
          currentMenu++;
          tft.drawString("> Invert output: <", textSide, downAmnt+(17*(currentMenu)));
          tft.setTextPadding(paddValue);
          tft.drawString(((invertOutput)?"True":"False"), valueSide, downAmnt+(17*(currentMenu)));
          while(digitalRead(settA) == LOW && !drawRun){delay(10);};
        }
      }
      if(currentMenu == 4) { //invert output
        if(digitalRead(settB) == LOW) {
          invertOutput = !invertOutput;
          tft.drawString(((invertOutput)?"True":"False"), valueSide, downAmnt+(17*currentMenu));
          while(digitalRead(settB) == LOW){delay(10);};
        }
        if(digitalRead(settA) == LOW || drawRun) {
          tft.setTextPadding(paddText);
          tft.drawString("Invert output:", textSide, downAmnt+(17*(currentMenu)));
          currentMenu++;
          tft.drawString("> Alarm buzzer: <", textSide, downAmnt+(17*(currentMenu)));
          tft.setTextPadding(paddValue);
          tft.drawString(((buzzerEna)?"True":"False"), valueSide, downAmnt+(17*(currentMenu)));
          while(digitalRead(settA) == LOW && !drawRun){delay(10);};
        }
      }
      if(currentMenu == 5) { //buzzer
        if(digitalRead(settB) == LOW) {
          buzzerEna = !buzzerEna;
          tft.drawString(((buzzerEna)?"True":"False"), valueSide, downAmnt+(17*currentMenu));
          while(digitalRead(settB) == LOW){delay(10);};
        }
        if(digitalRead(settA) == LOW || drawRun) {
          tft.setTextPadding(paddText);
          tft.drawString("Alarm buzzer:", textSide, downAmnt+(17*(currentMenu)));
          currentMenu++;
          tft.drawString("> Drag mode: <", textSide, downAmnt+(17*(currentMenu)));
          tft.setTextPadding(paddValue);
          tft.drawString(((dragEna)?"True":"False"), valueSide, downAmnt+(17*currentMenu));
          while(digitalRead(settA) == LOW && !drawRun){delay(10);};
        }
      }
      if(currentMenu == 6) { //drag
        if(digitalRead(settB) == LOW) {
          debounce = millis();
          while(digitalRead(settB) == LOW) {
            if(millis()>debounce+1000) {
              preferences.begin("settings", false);
              preferences.putULong("dragTime",0);
              preferences.end();
              tft.drawString("RESET", valueSide, downAmnt+(17*currentMenu));
              if(useImperial) {
                tft.drawString("0-60mph: "+getStringTime(),120,40);
              } else {
                tft.drawString("0-100kph: "+getStringTime(),120,40);
              }
              delay(200);
            }
          }
          dragEna = !dragEna;
          tft.drawString(((dragEna)?"True":"False"), valueSide, downAmnt+(17*currentMenu));
          delay(10);
        }
        if(digitalRead(settA) == LOW || drawRun) {
          tft.setTextPadding(paddText);
          tft.drawString("Drag mode:", textSide, downAmnt+(17*(currentMenu)));
          currentMenu++;
          tft.drawString("> Brightness: <", textSide, downAmnt+(17*(currentMenu)));
          tft.setTextPadding(paddValue);
          tft.drawNumber(bright, valueSide, downAmnt+(17*currentMenu));
          while(digitalRead(settA) == LOW && !drawRun){delay(10);};
        }
      }
      if(currentMenu == 7) { //Screen brightness
        if(digitalRead(settB) == LOW) {
          debounce = millis();
          while(digitalRead(settB) == LOW) {
            if(millis()>debounce+1000) {
              bright+=2;
              if(bright > 100) {
                bright = 2;
              }
              tft.drawNumber(bright, valueSide, downAmnt+(17*currentMenu));
              delay(20);
            }
          }
          bright+=2;
          if(bright > 100) {
            bright = 2;
          }
          tft.drawNumber(bright, valueSide, downAmnt+(17*currentMenu));
          delay(10);
        }
        if(digitalRead(settA) == LOW || drawRun) {
          tft.setTextPadding(paddText);
          tft.drawString("Brightness:", textSide, downAmnt+(17*(currentMenu)));
          currentMenu++;
          calSel = 0;
          drawCalSave(downAmnt+(17*currentMenu), calSel, nullptr);
          while(digitalRead(settA) == LOW && !drawRun){delay(10);};
        }
      }
      if(currentMenu == 8) { //G-Cali / save
        int rowY = downAmnt+(17*currentMenu);
        if(digitalRead(settB) == LOW && !drawRun) {
          if(calSel == 0) {
            while(digitalRead(settB) == LOW){delay(10);};
            gCalCmd = 1; // main loop runs the gyro calibration
            loopVar = false;
          } else {
            drawCalSave(rowY, calSel, ".....");
            saveSettings();
            delay(200);
            drawCalSave(rowY, calSel, "Saved");
            while(digitalRead(settB) == LOW){delay(10);};
          }
        }
        if(loopVar && (digitalRead(settA) == LOW || drawRun)) {
          if(calSel == 0 && !drawRun) {
            calSel = 1;
            drawCalSave(rowY, calSel, nullptr);
          } else {
            drawCalSave(rowY, -1, nullptr);
            calSel = 0;
            currentMenu++;
            tft.setTextPadding(paddText);
            tft.drawString("> Exit <", 120, downAmnt+(17*currentMenu));
          }
          while(digitalRead(settA) == LOW && !drawRun){delay(10);};
        }
      }
      if(currentMenu == 9) { //exit
        if(digitalRead(settB) == LOW) {
          loopVar = false;
        }
        if(digitalRead(settA) == LOW || drawRun) {
          tft.setTextPadding(paddText);
          tft.drawString("Exit", 120, downAmnt+(17*currentMenu));
          currentMenu = 0;
          tft.drawString("> Temp Alarm: <", textSide, downAmnt+(17*currentMenu));
          tft.setTextPadding(paddValue);
          tft.drawNumber(alarmTemp, valueSide, downAmnt+(17*(currentMenu)));
          while(digitalRead(settA) == LOW && !drawRun){delay(10);};
          drawRun = false;
        }
      }
    }
    invalidateGaugeCaches();
    applyTftPower();
  }
}