
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Preferences.h>

#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <DHT.h>
#include <TinyGPSPlus.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ESPmDNS.h>

// =====================================================
// FARMTRACE - ESP32-S3 N16R8
// Version 2: Backend-compatible records + persistent IDs
// =====================================================

// ================= PIN CONFIGURATION =================

// TFT
#define TFT_SCLK 12
#define TFT_MOSI 11
#define TFT_CS   10
#define TFT_DC   6
#define TFT_RST  7

// Sensors
#define DHT_PIN  4
#define DHT_TYPE DHT11
#define MQ6_PIN  5

// Tamper switch
#define TAMPER_PIN 1

// I2C
#define I2C_SDA 8
#define I2C_SCL 9

// GPS
#define GPS_RX 16
#define GPS_TX 17

// ESP32-CAM UART
#define CAM_RX 15
#define CAM_TX 13

// ================= RECORD CONFIGURATION =================

#define NODE_ID "NODE01"

// Highest previously verified NODE01 database record ID.
// Existing NVS reservation is migrated once; future IDs are persisted one at a time.
#define INITIAL_LAST_ID 20824UL
#define MIN_REPLAY_RECORD_ID 23000UL

// ================= TIMING =================

const unsigned long SAMPLE_INTERVAL = 5000;
const unsigned long CAM_TIMEOUT = 10000;

// ================= WIFI / MQTT =================
const char *WIFI_SSID = "iQOO";
const char *WIFI_PASSWORD = "vimal8877";
const char *MQTT_HOST = "FARMTRACE.local"; // Laptop mDNS hostname
const uint16_t MQTT_PORT = 1883;
const char *MQTT_RECORD_TOPIC = "trace/node01";
const char *MQTT_ACK_TOPIC = "trace/node01/ack";
const unsigned long MQTT_RETRY_INTERVAL = 5000;
const unsigned long ACK_WAIT_MS = 10000;
const unsigned long WIFI_CONNECT_TIMEOUT_MS = 15000;
const unsigned long REPLAY_RETRY_INTERVAL_MS = 10000;

WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);
unsigned long lastWiFiAttempt = 0;
unsigned long lastMqttAttempt = 0;
unsigned long wifiAttemptStarted = 0;
unsigned long lastReplayAttempt = 0;
bool wifiBeginIssued = false;
bool mdnsStarted = false;
IPAddress mqttBrokerIP;
bool replayInProgress = false;
// Persistent demonstration mode: pause old SD replay, keep live MQTT enabled.
bool demoMode = true;
bool backlogRecoveryComplete = false;
String receivedAck = "";
String serialCommandBuffer = "";

unsigned long previousRead = 0;

// ================= OBJECTS =================

Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_RST);
Adafruit_BMP280 bmp;
Adafruit_MPU6050 mpu;

DHT dht(DHT_PIN, DHT_TYPE);
TinyGPSPlus gps;

HardwareSerial GPSserial(2);
HardwareSerial CamSerial(1);

Preferences preferences;

// ================= RECORD COUNTER =================

uint32_t nextRecordID = 0;
uint32_t dashboardRecordID = 0;
bool counterReady = false;

String pendingStorageRecord = "";
bool pendingStorageRecordValid = false;
unsigned long lastStorageRetry = 0;
const unsigned long STORAGE_RETRY_INTERVAL_MS = 1000;

// ================= SENSOR STATUS =================

bool bmpReady = false;
bool mpuReady = false;

bool gpsValid = false;
bool tamperDetected = false;

float temperature = 0;
float humidity = 0;

float pressure = -1;
float bmpTemperature = -1;

float ax = 0;
float ay = 0;
float az = 0;

float gx = 0;
float gy = 0;
float gz = 0;

double latitude = 0;
double longitude = 0;

int satellites = 0;
int gasRaw = 0;

// ================= TRANSPORT MONITORING =================
float vehicleSpeedKmph = -1.0f;
String speedStatus = "UNAVAILABLE";
String stabilityStatus = "UNAVAILABLE";
String vibrationLevel = "UNAVAILABLE";
String shockEvent = "UNKNOWN";
String transportStatus = "MONITOR";

// Prototype thresholds; calibrate with the sensor mounted in the shipment box.
const float OVERSPEED_LIMIT_KMPH = 40.0f;
const float VIBRATION_MODERATE_MPS2 = 0.35f;
const float VIBRATION_HIGH_MPS2 = 1.00f;
const float SHOCK_THRESHOLD_MPS2 = 2.50f;
const float GYRO_UNSTABLE_RAD_S = 1.00f;

// ================= DISPLAY COLORS =================

#define BG       ST77XX_BLACK
#define WHITE    ST77XX_WHITE
#define GREEN    ST77XX_GREEN
#define YELLOW   ST77XX_YELLOW
#define CYAN     ST77XX_CYAN
#define RED      ST77XX_RED

enum DisplayStatus {
  STATUS_WAITING,
  STATUS_SAVING,
  STATUS_SAVED,
  STATUS_FAILED
};

DisplayStatus displayStatus = STATUS_WAITING;

// =====================================================
// PERSISTENT RECORD ID SYSTEM - ONE ID AT A TIME
// =====================================================

bool initializeRecordCounter() {
  if (!preferences.begin("farmtrace", false)) {
    Serial.println("ERROR: NVS INITIALIZATION FAILED");
    return false;
  }

  // Demo display mode is independent from offline synchronization.
  // Keep the saved display preference, but always recover pending SD records.
  demoMode = preferences.getBool("demoMode", true);
  backlogRecoveryComplete = false;

  // New format stores the next ID directly.
  uint32_t storedNext = preferences.getUInt("nextID", 0);

  if (storedNext == 0) {
    // One-time migration from the old 100-ID reservation scheme.
    // Skipping the remainder of the old reserved range prevents ID reuse.
    uint32_t oldReservedThrough = preferences.getUInt(
      "reservedThrough", INITIAL_LAST_ID
    );
    if (oldReservedThrough < INITIAL_LAST_ID) {
      oldReservedThrough = INITIAL_LAST_ID;
    }
    if (oldReservedThrough == UINT32_MAX) {
      Serial.println("ERROR: RECORD ID OVERFLOW DURING MIGRATION");
      return false;
    }

    storedNext = oldReservedThrough + 1;
    if (preferences.putUInt("nextID", storedNext) == 0) {
      Serial.println("ERROR: FAILED TO MIGRATE RECORD COUNTER");
      return false;
    }
    Serial.print("LEGACY ID COUNTER MIGRATED. NEXT ID: ");
    Serial.println(storedNext);
  }

  // Never move below the known backend maximum.
  if (storedNext <= INITIAL_LAST_ID) {
    storedNext = INITIAL_LAST_ID + 1;
    if (preferences.putUInt("nextID", storedNext) == 0) {
      Serial.println("ERROR: FAILED TO UPDATE ID BASELINE");
      return false;
    }
  }

  nextRecordID = storedNext;
  dashboardRecordID = nextRecordID;
  counterReady = true;

  Serial.println("RECORD COUNTER READY (INDIVIDUAL ID PERSISTENCE)");
  Serial.print("NEXT RECORD ID: ");
  Serial.println(nextRecordID);
  return true;
}

// Claim and persist the next ID before creating its record.
// A reset can create a gap, but can never reuse an already claimed ID.
bool claimRecordID(uint32_t &claimedID) {
  if (!counterReady || nextRecordID == UINT32_MAX) {
    Serial.println("ERROR: RECORD ID LIMIT OR COUNTER NOT READY");
    return false;
  }

  claimedID = nextRecordID;
  uint32_t followingID = nextRecordID + 1;

  if (preferences.putUInt("nextID", followingID) == 0) {
    Serial.println("ERROR: FAILED TO PERSIST NEXT RECORD ID");
    return false;
  }

  nextRecordID = followingID;
  dashboardRecordID = claimedID;
  return true;
}

// =====================================================
// TAMPER DETECTION
// =====================================================

void updateTamper() {

  int firstReading = digitalRead(TAMPER_PIN);

  delay(20);

  int secondReading = digitalRead(TAMPER_PIN);

  if (firstReading == secondReading) {
    tamperDetected = (secondReading == HIGH);
  }

  if (tamperDetected) {
    Serial.println("TAMPER DETECTED!");
  } else {
    Serial.println("ENCLOSURE SAFE");
  }
}

// =====================================================
// GPS UPDATE
// =====================================================

void updateGPS() {

  while (GPSserial.available()) {
    gps.encode(GPSserial.read());
  }

  gpsValid = gps.location.isValid() &&
             gps.location.age() < 10000;

  if (gpsValid) {
    latitude = gps.location.lat();
    longitude = gps.location.lng();
  }

  satellites = gps.satellites.isValid()
               ? gps.satellites.value()
               : 0;
}

// =====================================================
// SENSOR COLLECTION
// =====================================================

void readSensors() {

  // DHT11
  float t = dht.readTemperature();
  float h = dht.readHumidity();

  if (!isnan(t)) {
    temperature = t;
  }

  if (!isnan(h)) {
    humidity = h;
  }

  // BMP280
  if (bmpReady) {
    pressure = bmp.readPressure() / 100.0;
    bmpTemperature = bmp.readTemperature();
  }

  // MPU6050: retain raw axes and analyse a 1-second motion window.
  if (mpuReady) {
    const int MOTION_SAMPLES = 20;
    float sumSqDynamic = 0.0f;
    float maxDynamic = 0.0f;
    float gyroMagnitudeMax = 0.0f;

    for (int i = 0; i < MOTION_SAMPLES; i++) {
      sensors_event_t accel;
      sensors_event_t gyro;
      sensors_event_t tempEvent;
      mpu.getEvent(&accel, &gyro, &tempEvent);

      ax = accel.acceleration.x;
      ay = accel.acceleration.y;
      az = accel.acceleration.z;
      gx = gyro.gyro.x;
      gy = gyro.gyro.y;
      gz = gyro.gyro.z;

      float accelMagnitude = sqrtf(ax * ax + ay * ay + az * az);
      float dynamicAcceleration = fabsf(accelMagnitude - 9.80665f);
      float gyroMagnitude = sqrtf(gx * gx + gy * gy + gz * gz);

      sumSqDynamic += dynamicAcceleration * dynamicAcceleration;
      if (dynamicAcceleration > maxDynamic) maxDynamic = dynamicAcceleration;
      if (gyroMagnitude > gyroMagnitudeMax) gyroMagnitudeMax = gyroMagnitude;

      delay(50);
      updateGPS();
    }

    float vibrationRms = sqrtf(sumSqDynamic / MOTION_SAMPLES);

    shockEvent = (maxDynamic >= SHOCK_THRESHOLD_MPS2)
                 ? "SHOCK_DETECTED" : "NO_SHOCK";

    if (vibrationRms >= VIBRATION_HIGH_MPS2) {
      vibrationLevel = "HIGH";
    } else if (vibrationRms >= VIBRATION_MODERATE_MPS2) {
      vibrationLevel = "MODERATE";
    } else {
      vibrationLevel = "LOW";
    }

    stabilityStatus = (vibrationLevel == "HIGH" ||
                       gyroMagnitudeMax >= GYRO_UNSTABLE_RAD_S ||
                       shockEvent == "SHOCK_DETECTED")
                      ? "UNSTABLE" : "STABLE";
  } else {
    stabilityStatus = "UNAVAILABLE";
    vibrationLevel = "UNAVAILABLE";
    shockEvent = "UNKNOWN";
  }

  // GPS speed; never treat missing GPS as zero speed.
  updateGPS();
  if (gpsValid && gps.speed.isValid() && gps.speed.age() < 10000) {
    vehicleSpeedKmph = gps.speed.kmph();
    speedStatus = (vehicleSpeedKmph > OVERSPEED_LIMIT_KMPH)
                  ? "OVERSPEED" : "NORMAL";
  } else {
    vehicleSpeedKmph = 0.0f; // Numeric placeholder; status carries unavailability
    speedStatus = "UNAVAILABLE";
  }

  if (speedStatus == "OVERSPEED" || shockEvent == "SHOCK_DETECTED") {
    transportStatus = "CRITICAL";
  } else if (speedStatus == "UNAVAILABLE" ||
             stabilityStatus == "UNAVAILABLE") {
    transportStatus = "MONITOR";
  } else if (stabilityStatus == "UNSTABLE" ||
             vibrationLevel == "MODERATE" ||
             vibrationLevel == "HIGH") {
    transportStatus = "WARNING";
  } else {
    transportStatus = "SAFE";
  }

  // MQ-6
  gasRaw = analogRead(MQ6_PIN);

  // GPS
  updateGPS();

  // Tamper
  updateTamper();
}

// =====================================================
// TFT STATUS BAR
// =====================================================

void drawStatusBar() {

  // Portrait display: 128 x 160
  tft.fillRect(0, 142, 128, 18, BG);
  tft.setTextSize(1);

  switch (displayStatus) {

    case STATUS_WAITING:
      tft.fillRect(0, 142, 128, 18, CYAN);
      tft.setTextColor(ST77XX_BLACK);
      tft.setCursor(39, 148);
      tft.print("WAITING...");
      break;

    case STATUS_SAVING:
      tft.fillRect(0, 142, 128, 18, YELLOW);
      tft.setTextColor(ST77XX_BLACK);
      tft.setCursor(34, 148);
      tft.print("SAVING DATA...");
      break;

    case STATUS_SAVED:
      tft.fillRect(0, 142, 128, 18, GREEN);
      tft.setTextColor(ST77XX_BLACK);
      tft.setCursor(25, 148);
      tft.print("RECORD SAVED");
      break;

    case STATUS_FAILED:
      tft.fillRect(0, 142, 128, 18, RED);
      tft.setTextColor(WHITE);
      tft.setCursor(38, 148);
      tft.print("SAVE FAILED!");
      break;
  }
}

// Draw a compact pie-style circular percentage gauge.
void drawPieGauge(int cx, int cy, int radius, float percent, uint16_t color) {
  percent = constrain(percent, 0.0f, 100.0f);
  tft.fillCircle(cx, cy, radius, 0x2104);
  int steps = (int)(percent * 3.6f);
  for (int i = 0; i < steps; i++) {
    float a1 = (-90.0f + i) * 0.0174532925f;
    float a2 = (-90.0f + i + 1) * 0.0174532925f;
    int x1 = cx + (int)(cosf(a1) * radius);
    int y1 = cy + (int)(sinf(a1) * radius);
    int x2 = cx + (int)(cosf(a2) * radius);
    int y2 = cy + (int)(sinf(a2) * radius);
    tft.fillTriangle(cx, cy, x1, y1, x2, y2, color);
  }
  tft.drawCircle(cx, cy, radius, color);
}

// =====================================================
// TFT DASHBOARD - PORTRAIT 128x160
// =====================================================

void drawDashboard() {

  // Compact portrait dashboard (128 x 160), styled after the reference.
  // Sensor, storage, MQTT, replay and record-building logic are unchanged.
  const int W = tft.width();

  tft.fillScreen(BG);
  tft.setTextSize(1);

  // Header: node ID on the left, connection state in the middle,
  // and record ID on the right.
  tft.setTextColor(CYAN);
  tft.setCursor(4, 4);
  tft.print(NODE_ID);

  String idText = "#" + String(dashboardRecordID);
  int16_t bx, by;
  uint16_t bw, bh;
  tft.getTextBounds(idText, 0, 0, &bx, &by, &bw, &bh);
  int idX = W - bw - 4;
  tft.setTextColor(WHITE);
  tft.setCursor(idX, 4);
  tft.print(idText);

  // ONLINE means MQTT is connected; otherwise show OFFLINE.
  String linkText = mqttClient.connected() ? "ONLINE" : "OFFLINE";
  uint16_t linkW, linkH;
  tft.getTextBounds(linkText, 0, 0, &bx, &by, &linkW, &linkH);
  int linkX = (4 + 6 * 6 + idX - (int)linkW) / 2;
  if (linkX < 4 + 6 * 6 + 1) linkX = 4 + 6 * 6 + 1;
  tft.setTextColor(mqttClient.connected() ? GREEN : RED);
  tft.setCursor(linkX, 4);
  tft.print(linkText);

  tft.drawFastHLine(3, 17, W - 6, 0x7BEF);

  // Three sensor cards on the left with pie-style percentage gauges.
  const int leftX = 3;
  const int leftW = 83;
  const int cardH = 30;
  const int cardGap = 3;
  const int topY = 21;

  // Temperature: gauge scaled to a 0-50 C display range.
  tft.drawRoundRect(leftX, topY, leftW, cardH, 4, 0x4208);
  drawPieGauge(13, topY + 15, 8, (bmpReady && bmpTemperature >= 0.0f) ? (bmpTemperature / 50.0f) * 100.0f : 0.0f, YELLOW);
  tft.setTextColor(WHITE);
  tft.setCursor(25, topY + 5);
  tft.print("TEMP");
  tft.setTextColor(YELLOW);
  tft.setCursor(25, topY + 17);
  if (bmpReady && bmpTemperature >= 0.0f) tft.printf("%.1f C", bmpTemperature); else tft.print("--.- C");

  // Humidity: native 0-100 percent range.
  int y = topY + cardH + cardGap;
  tft.drawRoundRect(leftX, y, leftW, cardH, 4, 0x4208);
  drawPieGauge(13, y + 15, 8, humidity, CYAN);
  tft.setTextColor(WHITE);
  tft.setCursor(25, y + 5);
  tft.print("HUMIDITY");
  tft.setTextColor(CYAN);
  tft.setCursor(25, y + 17);
  tft.printf("%.1f%%", humidity);

  // MQ-6 raw ADC: scaled to the ESP32 12-bit ADC range (0-4095).
  y += cardH + cardGap;
  tft.drawRoundRect(leftX, y, leftW, cardH, 4, 0x4208);
  drawPieGauge(13, y + 15, 8, (gasRaw / 4095.0f) * 100.0f, GREEN);
  tft.setTextColor(WHITE);
  tft.setCursor(25, y + 5);
  tft.print("MQ-6 RAW");
  tft.setTextColor(GREEN);
  tft.setCursor(25, y + 17);
  tft.print(gasRaw);

  // Compact pressure panel at upper-right.
  // Its lower space is reused for live GPS vehicle speed.
  const int px = 89;
  const int pw = W - px - 3;
  const int pressureH = 68;
  tft.drawRoundRect(px, topY, pw, pressureH, 4, CYAN);
  tft.setTextColor(CYAN);
  tft.setCursor(px + 4, topY + 5);
  tft.print("PRES");
  tft.drawFastHLine(px + 4, topY + 16, pw - 8, 0x4208);

  float pressurePct = ((pressure - 900.0f) / 200.0f) * 100.0f;
  drawPieGauge(px + (pw / 2), topY + 34, 9,
               (bmpReady && pressure > 0) ? pressurePct : 0.0f, YELLOW);
  tft.setTextColor(WHITE);
  char pressureText[10];
  if (bmpReady && pressure > 0) {
    snprintf(pressureText, sizeof(pressureText), "%.0f", pressure);
  } else {
    snprintf(pressureText, sizeof(pressureText), "---");
  }
  int16_t tx, ty;
  uint16_t tw, th;
  tft.getTextBounds(pressureText, 0, 0, &tx, &ty, &tw, &th);
  tft.setCursor(px + (pw - tw) / 2, topY + 48);
  tft.print(pressureText);
  tft.setTextColor(YELLOW);
  tft.setCursor(px + 8, topY + 57);
  tft.print("hPa");

  // Vehicle-speed card occupies the freed lower-right area.
  const int speedY = topY + pressureH + 3;
  const int speedH = 28;
  tft.drawRoundRect(px, speedY, pw, speedH, 4, CYAN);
  tft.setTextColor(CYAN);
  tft.setCursor(px + 4, speedY + 3);
  tft.print("SPEED");
  tft.setTextColor(speedStatus == "OVERSPEED" ? RED : GREEN);
  tft.setCursor(px + 4, speedY + 15);
  if (speedStatus == "UNAVAILABLE") {
    tft.print("--.-");
  } else {
    tft.printf("%.1f", vehicleSpeedKmph);
  }

  // Bottom telemetry strip: GPS and tamper state.
  tft.drawFastHLine(3, 122, W - 6, 0x7BEF);
  tft.setTextColor(WHITE);
  tft.setCursor(4, 126);
  tft.print("GPS ");
  tft.setTextColor(gpsValid ? GREEN : YELLOW);
  tft.print(gpsValid ? "FIX" : "--");

  tft.setCursor(55, 126);
  tft.setTextColor(tamperDetected ? RED : GREEN);
  tft.print(tamperDetected ? "TAMPER!" : "SAFE");

  drawStatusBar();
}

// =====================================================
// BACKEND-COMPATIBLE RECORD BUILDER
// =====================================================

String buildRecord(uint32_t recordID) {

  String record;
  record.reserve(400);

  record += "NODE_ID=";
  record += NODE_ID;

  record += ",RECORD_ID=";
  record += String(recordID);

  record += ",UPTIME_MS=";
  record += String(millis());

  record += ",GPS_FIX=";
  record += String(gpsValid ? 1 : 0);

  record += ",LAT=";
  record += String(latitude, 6);

  record += ",LON=";
  record += String(longitude, 6);

  record += ",SAT=";
  record += String(satellites);

  record += ",TEMP=";
  record += String(temperature, 2);

  record += ",HUM=";
  record += String(humidity, 2);

  record += ",PRESSURE=";
  record += String(pressure, 2);

  record += ",BMP_TEMP=";
  record += String(bmpTemperature, 2);

  record += ",ACC_X=";
  record += String(ax, 2);

  record += ",ACC_Y=";
  record += String(ay, 2);

  record += ",ACC_Z=";
  record += String(az, 2);

  record += ",GYRO_X=";
  record += String(gx, 3);

  record += ",GYRO_Y=";
  record += String(gy, 3);

  record += ",GYRO_Z=";
  record += String(gz, 3);

  record += ",TAMPER=";
  record += String(tamperDetected ? 1 : 0);

  record += ",GAS_RAW=";
  record += String(gasRaw);

  record += ",VEHICLE_SPEED_KMPH=";
  record += String(vehicleSpeedKmph, 2);

  record += ",SPEED_STATUS=";
  record += speedStatus;

  record += ",STABILITY_STATUS=";
  record += stabilityStatus;

  record += ",VIBRATION_LEVEL=";
  record += vibrationLevel;

  record += ",SHOCK_EVENT=";
  record += shockEvent;

  record += ",TRANSPORT_STATUS=";
  record += transportStatus;

  return record;
}

// =====================================================
// CAM SD STORAGE
// =====================================================

bool checkCAMResponse(const String &expected, unsigned long timeout) {

  unsigned long start = millis();

  while (millis() - start < timeout) {

    updateGPS();

    if (CamSerial.available()) {

      String response = CamSerial.readStringUntil('\n');
      response.trim();

      if (response.length() == 0) {
        continue;
      }

      Serial.println("CAM: " + response);

      if (response == expected) {
        return true;
      }

      if (response == "WRITE_FAILED" ||
          response == "WRITE_ERROR" ||
          response == "SD_ERROR") {
        return false;
      }
    }
  }

  return false;
}

bool setCAMReplayPaused(bool paused) {
  while (CamSerial.available()) CamSerial.read();
  CamSerial.println(paused ? "DEMO_MODE" : "RESUME_BACKLOG");
  const String expected = paused ? "DEMO_MODE_OK" : "BACKLOG_RESUMED";
  if (!checkCAMResponse(expected, CAM_TIMEOUT)) {
    Serial.println("CAM replay-mode confirmation failed");
    return false;
  }
  return true;
}

void setDemonstrationMode(bool enabled) {
  if (enabled == demoMode) {
    Serial.println(enabled ? "DEMO MODE IS ALREADY ON" : "BACKLOG MODE IS ALREADY ON");
    return;
  }

  if (preferences.putBool("demoMode", enabled) == 0) {
    Serial.println("MODE CHANGE ERROR: COULD NOT SAVE MODE TO NVS");
    return;
  }

  demoMode = enabled;
  Serial.println(enabled
    ? "DEMO DISPLAY ENABLED: OFFLINE SYNC CONTINUES INDEPENDENTLY."
    : "DEMO DISPLAY DISABLED: OFFLINE SYNC CONTINUES.");
}

void processSerialCommands() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      serialCommandBuffer.trim();
      if (serialCommandBuffer.equalsIgnoreCase("DEMO_MODE")) {
        setDemonstrationMode(true);
      } else if (serialCommandBuffer.equalsIgnoreCase("RESUME_BACKLOG")) {
        setDemonstrationMode(false);
      } else if (serialCommandBuffer.length()) {
        Serial.println("COMMANDS: DEMO_MODE | RESUME_BACKLOG");
      }
      serialCommandBuffer = "";
    } else if (c != '\r') {
      if (serialCommandBuffer.length() < 40) serialCommandBuffer += c;
      else serialCommandBuffer = "";
    }
  }
}

bool checkCAMStatus() {

  while (CamSerial.available()) {
    CamSerial.read();
  }

  CamSerial.println("STATUS");

  return checkCAMResponse("SD_OK", CAM_TIMEOUT);
}

bool saveToCAM(const String &record) {

  CamSerial.println("WRITE:" + record);

  Serial.println("S3 SENT: WRITE:" + record);

  if (checkCAMResponse("WRITE_OK", CAM_TIMEOUT)) {
    return true;
  }

  Serial.println("CAM WRITE FAILED OR TIMEOUT");

  return false;
}

// =====================================================
// WIFI / MQTT / ACK / SD REPLAY
// =====================================================

String extractRecordID(const String &record) {
  int start = record.indexOf("RECORD_ID=");
  if (start < 0) return "";
  start += 10;
  int end = record.indexOf(',', start);
  if (end < 0) end = record.length();
  return record.substring(start, end);
}

void mqttCallback(char *topic, byte *payload, unsigned int length) {
  String message;
  message.reserve(length + 1);
  for (unsigned int i = 0; i < length; i++) message += (char)payload[i];
  message.trim();

  Serial.println("MQTT ACK RECEIVED: " + message);
  if (String(topic) != MQTT_ACK_TOPIC || !message.startsWith("ACK,")) return;

  // Accept both formats seen in project logs:
  // ACK,<record_id> and ACK,<node_id>,<record_id>.
  int firstComma = message.indexOf(',');
  int secondComma = message.indexOf(',', firstComma + 1);
  String ackNode = NODE_ID;
  String ackID;

  if (secondComma < 0) {
    ackID = message.substring(firstComma + 1);
  } else {
    ackNode = message.substring(firstComma + 1, secondComma);
    ackID = message.substring(secondComma + 1);
  }
  ackNode.trim();
  ackID.trim();

  if (ackNode == NODE_ID && ackID.length() > 0) {
    if (receivedAck == ackID) {
      Serial.println("DUPLICATE ACK IGNORED: " + ackID);
      return;
    }
    receivedAck = ackID;
    Serial.println("ACK MATCH CANDIDATE: " + receivedAck);
  }
}

void maintainWiFiMQTT() {
  if (WiFi.status() == WL_CONNECTED) {
    wifiBeginIssued = false;
    if (!mqttClient.connected() &&
        millis() - lastMqttAttempt >= MQTT_RETRY_INTERVAL) {
      lastMqttAttempt = millis();
      Serial.print("Resolving MQTT broker ");
      Serial.println(MQTT_HOST);

      if (!mdnsStarted) {
        mdnsStarted = MDNS.begin("farmtrace-node01");
        if (!mdnsStarted) {
          Serial.println("mDNS responder initialization failed");
          return;
        }
      }

      mqttBrokerIP = MDNS.queryHost("FARMTRACE", 2000);
      if (mqttBrokerIP == IPAddress(0, 0, 0, 0)) {
        Serial.println("FARMTRACE.local not found; will retry");
        return;
      }

      Serial.print("FARMTRACE.local resolved to ");
      Serial.println(mqttBrokerIP);
      mqttClient.setServer(mqttBrokerIP, MQTT_PORT);

      String clientID = "FARMTRACE_NODE01_" + String((uint32_t)ESP.getEfuseMac(), HEX);
      if (mqttClient.connect(clientID.c_str())) {
        Serial.println("MQTT CONNECTED");
        mqttClient.subscribe(MQTT_ACK_TOPIC, 1);
        Serial.println("Subscribed to ACK topic: " + String(MQTT_ACK_TOPIC));
      } else {
        Serial.print("MQTT CONNECT FAILED, state=");
        Serial.println(mqttClient.state());
      }
    }
    if (mqttClient.connected()) mqttClient.loop();
    return;
  }

  if (mqttClient.connected()) mqttClient.disconnect();

  // Do not call WiFi.begin repeatedly while the station is already connecting.
  if (!wifiBeginIssued ||
      (millis() - wifiAttemptStarted >= WIFI_CONNECT_TIMEOUT_MS)) {
    if (wifiBeginIssued) {
      Serial.println("Wi-Fi connection attempt timed out; restarting attempt");
      WiFi.disconnect(false, false);
      delay(100);
    }
    Serial.println("Connecting to iQOO hotspot...");
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    wifiBeginIssued = true;
    wifiAttemptStarted = millis();
  }
}

bool waitForRecordAck(const String &recordID, unsigned long timeoutMs) {
  unsigned long started = millis();
  while (millis() - started < timeoutMs) {
    maintainWiFiMQTT();
    if (receivedAck == recordID) {
      Serial.println("MATCHING SERVER ACK: " + recordID);
      return true;
    }
    if (WiFi.status() != WL_CONNECTED || !mqttClient.connected()) break;
    delay(5);
  }
  Serial.println("ACK TIMEOUT FOR RECORD: " + recordID);
  return false;
}

bool markCAMRecordAcknowledged(const String &recordID) {
  CamSerial.println("ACK:" + recordID);
  unsigned long started = millis();
  while (millis() - started < CAM_TIMEOUT) {
    if (CamSerial.available()) {
      String response = CamSerial.readStringUntil('\n');
      response.trim();
      if (response == "ACK_OK:" + recordID) {
        Serial.println("SD RECORD MARKED ACKNOWLEDGED: " + recordID);
        return true;
      }
      if (response == "ACK_FAILED") return false;
    }
    maintainWiFiMQTT();
    delay(5);
  }
  Serial.println("CAM ACK TIMEOUT: " + recordID);
  return false;
}

bool publishAndAckRecord(const String &record, bool markSD) {
  if (!mqttClient.connected()) return false;

  String id = extractRecordID(record);
  if (id.length() == 0) {
    Serial.println("Cannot publish: RECORD_ID missing");
    return false;
  }

  // Clear the previous ACK BEFORE publishing. Clearing it inside the wait
  // function caused a race when the backend ACK arrived immediately.
  receivedAck = "";
  Serial.println("MQTT PUBLISH RECORD: " + id);
  bool sent = mqttClient.publish(MQTT_RECORD_TOPIC, record.c_str(), false);
  if (!sent) {
    Serial.println("MQTT PUBLISH FAILED: " + id);
    return false;
  }

  if (!waitForRecordAck(id, ACK_WAIT_MS)) return false;
  if (markSD && !markCAMRecordAcknowledged(id)) return false;
  return true;
}

bool requestNextPendingFromCAM(String &record, bool &noPending) {
  noPending = false;
  // The CAM firmware returns one DATA:<record>, NO_PENDING, or SD_ERROR line.
  // Do not flush RX here: delayed DATA is valid and flushing caused lost replies.
  CamSerial.println("READ_NEXT");
  unsigned long started = millis();
  while (millis() - started < 30000UL) {
    if (CamSerial.available()) {
      String line = CamSerial.readStringUntil('\n');
      line.trim();
      if (line.startsWith("DATA:")) {
        record = line.substring(5);
        String idText = extractRecordID(record);
        if (idText.length() == 0) return false;
        char *endPtr = nullptr;
        unsigned long numericId = strtoul(idText.c_str(), &endPtr, 10);
        if (endPtr == idText.c_str() || *endPtr != '\0') {
          Serial.println("REPLAY SAFETY STOP: invalid record ID: " + idText);
          return false;
        }
        if (numericId < MIN_REPLAY_RECORD_ID) {
          Serial.println("REPLAY SAFETY STOP: CAM FIRMWARE IS NOT APPLYING THE 23000 CUTOFF.");
          Serial.println("CAM returned old record " + idText + "; do not ACK or upload it.");
          return false;
        }
        return true;
      }
      if (line == "NO_PENDING") { noPending = true; return false; }
      if (line == "SD_ERROR") {
        Serial.println("CAM reports SD_ERROR during READ_NEXT");
        return false;
      }
      if (line.length()) Serial.println("CAM REPLAY INFO: " + line);
    }
    delay(2);
  }
  Serial.println("CAM READ_NEXT TIMEOUT AFTER 30 SECONDS");
  return false;
}

bool replayPendingSDRecords() {
  if (replayInProgress || !mqttClient.connected()) return false;

  replayInProgress = true;
  Serial.println();
  Serial.println("========== BACKLOG RECOVERY START ==========");
  Serial.println("Live MQTT publishing is PAUSED until backlog is empty.");

  size_t completed = 0;
  bool reachedEmpty = false;

  // Drain the complete eligible backlog in this recovery session.
  while (true) {
    maintainWiFiMQTT();

    if (WiFi.status() != WL_CONNECTED || !mqttClient.connected()) {
      Serial.println("BACKLOG RECOVERY PAUSED: network disconnected.");
      break;
    }

    String record;
    bool noPending = false;

    if (!requestNextPendingFromCAM(record, noPending)) {
      if (noPending) {
        reachedEmpty = true;
        Serial.println("CAM REPORTS NO MORE ELIGIBLE PENDING RECORDS.");
      } else {
        Serial.println("BACKLOG RECOVERY PAUSED: CAM response missing/error.");
      }
      break;
    }

    String id = extractRecordID(record);
    Serial.println("RECOVERING SD RECORD: " + id);

    if (!publishAndAckRecord(record, true)) {
      Serial.println("BACKLOG RECOVERY STOPPED AT " + id +
                     "; record remains pending on SD.");
      break;
    }

    completed++;
    Serial.print("BACKLOG RECORDS RECOVERED: ");
    Serial.println(completed);
    delay(2);
  }

  Serial.print("TOTAL RECOVERED THIS SESSION: ");
  Serial.println(completed);

  if (reachedEmpty) {
    Serial.println("BACKLOG CLEAR. LIVE PUBLISHING MAY RESUME.");
  } else {
    Serial.println("BACKLOG NOT YET CLEAR. LIVE PUBLISHING REMAINS PAUSED.");
  }

  Serial.println("========== BACKLOG RECOVERY END ==========");
  replayInProgress = false;
  return reachedEmpty;
}

// =====================================================
// RETRY THE SAME RECORD UNTIL CAM CONFIRMS SD STORAGE
// =====================================================

void servicePendingStorage() {
  if (!pendingStorageRecordValid) return;
  if (lastStorageRetry != 0 &&
      millis() - lastStorageRetry < STORAGE_RETRY_INTERVAL_MS) return;

  lastStorageRetry = millis();
  if (!saveToCAM(pendingStorageRecord)) {
    Serial.println("STORAGE NOT CONFIRMED. KEEPING SAME RECORD ID FOR RETRY.");
    displayStatus = STATUS_FAILED;
    drawDashboard();
    return;
  }

  String storedRecord = pendingStorageRecord;
  String storedID = extractRecordID(storedRecord);
  pendingStorageRecord = "";
  pendingStorageRecordValid = false;

  Serial.println("SENSOR RECORD SAVED SUCCESSFULLY: " + storedID);
  displayStatus = STATUS_SAVED;
  drawDashboard();

  if (mqttClient.connected() && backlogRecoveryComplete) {
    if (!publishAndAckRecord(storedRecord, true)) {
      backlogRecoveryComplete = false;
      Serial.println("LIVE UPLOAD NOT CONFIRMED: RECORD REMAINS PENDING ON SD.");
    }
  } else {
    Serial.println("RECORD QUEUED ON SD: BACKLOG RECOVERY HAS PRIORITY.");
  }
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("================================");
  Serial.println(" FARMTRACE SENSOR SYSTEM");
  Serial.println(" ESP32-S3 N16R8");
  Serial.println("================================");

  // Persistent ID system
  if (!initializeRecordCounter()) {

    Serial.println("FATAL: RECORD COUNTER NOT READY");

    while (true) {
      delay(1000);
    }
  }

  // Tamper switch
  pinMode(TAMPER_PIN, INPUT_PULLUP);

  // TFT
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);

  tft.initR(INITR_BLACKTAB);
  tft.setRotation(0);
  tft.fillScreen(BG);

  tft.setTextSize(2);
  tft.setTextColor(CYAN);
  tft.setCursor(15, 30);
  tft.println("FARMTRACE");

  tft.setTextSize(1);
  tft.setTextColor(WHITE);
  tft.setCursor(15, 60);
  tft.println("Starting sensors...");

  // DHT11
  dht.begin();

  // MQ-6 ADC
  analogReadResolution(12);
  analogSetPinAttenuation(MQ6_PIN, ADC_11db);
  pinMode(MQ6_PIN, INPUT);

  // I2C
  Wire.begin(I2C_SDA, I2C_SCL);

  // BMP280
  bmpReady = bmp.begin(0x76);

  if (!bmpReady) {
    bmpReady = bmp.begin(0x77);
  }

  Serial.println(
    bmpReady ? "BMP280 READY" : "BMP280 ERROR"
  );

  // MPU6050
  mpuReady = mpu.begin();

  Serial.println(
    mpuReady ? "MPU6050 READY" : "MPU6050 ERROR"
  );

  // GPS
  GPSserial.begin(
    9600,
    SERIAL_8N1,
    GPS_RX,
    GPS_TX
  );

  // ESP32-CAM
  CamSerial.setRxBufferSize(32768);
  CamSerial.begin(
    9600,
    SERIAL_8N1,
    CAM_RX,
    CAM_TX
  );

  CamSerial.setTimeout(50);

  delay(500);

  // Storage status
  if (checkCAMStatus()) {
    Serial.println("CAM SD STORAGE READY");
  } else {
    Serial.println("CAM SD STATUS NOT CONFIRMED");
  }
  // Always request replay enable, even if the first STATUS handshake raced.
  if (!setCAMReplayPaused(false)) {
    Serial.println("WARNING: CAM BACKLOG RESUME NOT CONFIRMED; WILL RETRY.");
  }

  updateTamper();

  Serial.println();
  Serial.println("FARMTRACE READY");
  Serial.println(demoMode
    ? "DEMO DISPLAY MODE ENABLED; OFFLINE SYNC ACTIVE"
    : "NORMAL DISPLAY MODE; OFFLINE SYNC ACTIVE");
  Serial.println("Replay filter: RECORD_ID >= 23000");
  Serial.println("Expected CAM firmware: FARMTRACE_CAM_REPLAY23000_V2");
  Serial.println("Serial commands: DEMO_MODE | RESUME_BACKLOG");
  Serial.println("Waiting for sensor cycle...");

  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(1024);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  maintainWiFiMQTT();

  drawDashboard();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  processSerialCommands();
  maintainWiFiMQTT();

  // Offline recovery is independent of demo display mode.
  if (!mqttClient.connected()) {
    backlogRecoveryComplete = false;
  }

  if (mqttClient.connected() && !backlogRecoveryComplete &&
      millis() - lastReplayAttempt >= REPLAY_RETRY_INTERVAL_MS) {
    lastReplayAttempt = millis();
    if (setCAMReplayPaused(false) && replayPendingSDRecords()) {
      backlogRecoveryComplete = true;
    }
  }

  updateGPS();
  servicePendingStorage();

  if (!pendingStorageRecordValid &&
      millis() - previousRead >= SAMPLE_INTERVAL) {

    previousRead = millis();

    if (!counterReady) {
      Serial.println("ERROR: ID COUNTER NOT READY");
      return;
    }

    Serial.println();
    Serial.println("========== NEW RECORD ==========");

    readSensors();

    uint32_t claimedID = 0;
    if (!claimRecordID(claimedID)) {
      Serial.println("FATAL: COULD NOT CLAIM A UNIQUE RECORD ID");
      counterReady = false;
      return;
    }

    String record = buildRecord(claimedID);
    pendingStorageRecord = record;
    pendingStorageRecordValid = true;
    lastStorageRetry = 0;

    Serial.println("SENSOR RECORD:");
    Serial.println(record);
    Serial.println("TRANSPORT MONITOR:");
    Serial.printf("Speed: %.2f km/h | %s\\n", vehicleSpeedKmph, speedStatus.c_str());
    Serial.printf("Stability: %s | Vibration: %s | Shock: %s\\n",
                  stabilityStatus.c_str(), vibrationLevel.c_str(), shockEvent.c_str());
    Serial.printf("Overall transport: %s\\n", transportStatus.c_str());

    displayStatus = STATUS_SAVING;
    drawDashboard();
    Serial.println("================================");
  }
}

