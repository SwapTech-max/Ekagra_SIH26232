#include <Arduino.h>
#include "FS.h"
#include "SD_MMC.h"
#include <Preferences.h>
#include <string.h>

// FarmTrace ESP32-CAM (AI-Thinker) SD storage controller
// UART0: GPIO3 RX, GPIO1 TX. S3 TX13 -> CAM RX3; S3 RX15 <- CAM TX1.
// Disconnect S3 UART wires while flashing this board.

static const char *LOG_FILE = "/farmtrace_log.txt";
static const char *ACK_FILE = "/farmtrace_ack.txt";
static const uint32_t MIN_REPLAY_RECORD_ID = 23000UL;
static const char *CAM_FIRMWARE_TAG = "FARMTRACE_CAM_REPLAY23000_V2";
static String inputLine;
static Preferences replayPrefs;
static bool replayPaused = true; // Default safe state: preserve backlog for demo.

// Compact ACK cache for the current FarmTrace ID range (0..65535).
// 65536 bits = 8 KB. IDs above this range use an exact SD-file lookup.
static const uint32_t ACK_CACHE_MAX_ID = 65535UL;
static uint32_t ackBits[2048] = {0};
static String lastWrittenRecordID = "";
// Byte cursor for incremental replay. Avoid rescanning the 21k+ pre-cutoff history on every request.
static uint32_t replayScanOffset = 0;

String getRecordId(const String &record) {
  int p = record.indexOf("RECORD_ID=");
  if (p < 0) return "";
  p += 10;
  int e = record.indexOf(',', p);
  if (e < 0) e = record.length();
  return record.substring(p, e);
}

bool parseNumericID(const String &id, uint32_t &value) {
  if (!id.length()) return false;
  char *endPtr = nullptr;
  unsigned long parsed = strtoul(id.c_str(), &endPtr, 10);
  if (endPtr == id.c_str() || *endPtr != '\0' || parsed > UINT32_MAX) return false;
  value = (uint32_t)parsed;
  return true;
}

void setAckCache(uint32_t id) {
  if (id <= ACK_CACHE_MAX_ID) {
    ackBits[id >> 5] |= (1UL << (id & 31));
  }
}

bool getAckCache(uint32_t id) {
  if (id > ACK_CACHE_MAX_ID) return false;
  return (ackBits[id >> 5] & (1UL << (id & 31))) != 0;
}

bool isAcknowledged(const String &id) {
  uint32_t numericID = 0;
  if (parseNumericID(id, numericID) && numericID <= ACK_CACHE_MAX_ID) {
    return getAckCache(numericID);
  }

  // Exact fallback for IDs above the compact cache range.
  File f = SD_MMC.open(ACK_FILE, FILE_READ);
  if (!f) return false;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line == id) {
      f.close();
      return true;
    }
  }
  f.close();
  return false;
}

void loadAckCache() {
  memset(ackBits, 0, sizeof(ackBits));
  File f = SD_MMC.open(ACK_FILE, FILE_READ);
  if (!f) return;

  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    uint32_t id = 0;
    if (parseNumericID(line, id)) setAckCache(id);
  }
  f.close();
}

void findLastWrittenRecord() {
  lastWrittenRecordID = "";
  replayScanOffset = 0;
  File f = SD_MMC.open(LOG_FILE, FILE_READ);
  if (!f) return;

  while (f.available()) {
    uint32_t lineStart = (uint32_t)f.position();
    String record = f.readStringUntil('\n');
    record.trim();
    if (!record.length()) continue;
    String id = getRecordId(record);
    if (id.length()) {
      lastWrittenRecordID = id;
      uint32_t numericID = 0;
      if (replayScanOffset == 0 && parseNumericID(id, numericID) &&
          numericID >= MIN_REPLAY_RECORD_ID) {
        replayScanOffset = lineStart;
      }
    }
  }
  // If no eligible record existed at boot, begin at the old EOF so newly
  // appended records can be picked up without rescanning historical data.
  if (replayScanOffset == 0) replayScanOffset = (uint32_t)f.size();
  f.close();
}

bool appendAck(const String &id) {
  if (id.length() == 0) return false;
  if (isAcknowledged(id)) return true;

  File f = SD_MMC.open(ACK_FILE, FILE_APPEND);
  if (!f) return false;

  size_t n = f.println(id);
  f.flush();
  f.close();

  if (n > 0) {
    uint32_t numericID = 0;
    if (parseNumericID(id, numericID)) setAckCache(numericID);
    return true;
  }
  return false;
}

bool appendRecord(const String &record) {
  if (record.length() == 0) return false;
  String id = getRecordId(record);
  if (id.length() == 0) return false;

  // A retry after a lost WRITE_OK must not append the same newest record twice.
  if (id == lastWrittenRecordID) return true;

  File f = SD_MMC.open(LOG_FILE, FILE_APPEND);
  if (!f) return false;

  size_t n = f.println(record);
  f.flush();
  f.close();

  if (n > 0) {
    lastWrittenRecordID = id;
    return true;
  }
  return false;
}

void sendNextPending() {
  File f = SD_MMC.open(LOG_FILE, FILE_READ);
  if (!f) {
    Serial.println("SD_ERROR");
    return;
  }

  // Continue from the previous scan position. The first eligible record is
  // indexed at boot, so records below 23000 are never rescanned per request.
  if (!f.seek(replayScanOffset)) {
    f.close();
    Serial.println("SD_ERROR");
    return;
  }

  while (f.available()) {
    uint32_t lineStart = (uint32_t)f.position();
    String record = f.readStringUntil('\n');
    record.trim();
    if (record.length() == 0) {
      replayScanOffset = (uint32_t)f.position();
      continue;
    }

    String id = getRecordId(record);
    uint32_t numericID = 0;
    if (!parseNumericID(id, numericID) || numericID < MIN_REPLAY_RECORD_ID) {
      replayScanOffset = (uint32_t)f.position();
      continue;
    }

    if (!isAcknowledged(id)) {
      // Keep cursor at this record. After ACK, next READ_NEXT skips it and
      // proceeds immediately to the next eligible record.
      replayScanOffset = lineStart;
      f.close();
      Serial.print("DATA:");
      Serial.println(record);
      return;
    }

    replayScanOffset = (uint32_t)f.position();
  }

  replayScanOffset = (uint32_t)f.size();
  f.close();
  Serial.println("NO_PENDING");
}

void processCommand(String cmd) {
  cmd.trim();

  if (cmd == "STATUS") {
    Serial.println(SD_MMC.cardType() == CARD_NONE ? "SD_ERROR" : "SD_OK");
    return;
  }

  if (cmd.startsWith("WRITE:")) {
    String record = cmd.substring(6);
    Serial.println(appendRecord(record) ? "WRITE_OK" : "WRITE_FAILED");
    return;
  }

  if (cmd == "DEMO_MODE") {
    replayPaused = true;
    replayPrefs.putBool("replayPaused", true);
    Serial.println("DEMO_MODE_OK");
    return;
  }

  if (cmd == "RESUME_BACKLOG") {
    replayPaused = false;
    replayPrefs.putBool("replayPaused", false);
    Serial.println("BACKLOG_RESUMED");
    return;
  }

  if (cmd == "READ_NEXT") {
    if (replayPaused) {
      Serial.println("REPLAY_PAUSED");
    } else {
      sendNextPending();
    }
    return;
  }

  if (cmd.startsWith("ACK:")) {
    String id = cmd.substring(4);
    Serial.println(appendAck(id) ? "ACK_OK:" + id : "ACK_FAILED");
    return;
  }

  if (cmd == "READ_PENDING") {
    Serial.println("USE_READ_NEXT");
    return;
  }

  if (cmd.length()) Serial.println("UNKNOWN_COMMAND");
}

void setup() {
  Serial.begin(9600);
  Serial.setTimeout(50);
  delay(500);

  if (!SD_MMC.begin("/sdcard", true) || SD_MMC.cardType() == CARD_NONE) {
    Serial.println("SD_ERROR");
    return;
  }

  // Persistent replay lock. Default ON; existing SD records are never changed.
  replayPrefs.begin("ftReplay", false);
  replayPaused = replayPrefs.getBool("replayPaused", true);

  // Create files only if absent. Never truncate or erase existing history.
  if (!SD_MMC.exists(LOG_FILE)) {
    File f = SD_MMC.open(LOG_FILE, FILE_WRITE);
    if (f) f.close();
  }
  if (!SD_MMC.exists(ACK_FILE)) {
    File f = SD_MMC.open(ACK_FILE, FILE_WRITE);
    if (f) f.close();
  }

  loadAckCache();
  findLastWrittenRecord();

  Serial.println(CAM_FIRMWARE_TAG);
  Serial.println("SD_OK");
  Serial.println(replayPaused
    ? "DEMO MODE: HISTORICAL REPLAY PAUSED"
    : "BACKLOG MODE: HISTORICAL REPLAY ENABLED");
  Serial.print("REPLAY CUTOFF: ");
  Serial.println(MIN_REPLAY_RECORD_ID);
  Serial.print("LAST LOGGED RECORD ID: ");
  Serial.println(lastWrittenRecordID);
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();

    if (c == '\n') {
      processCommand(inputLine);
      inputLine = "";
    } else if (c != '\r') {
      if (inputLine.length() < 1200) {
        inputLine += c;
      } else {
        inputLine = "";
        Serial.println("COMMAND_TOO_LONG");
      }
    }
  }
}


