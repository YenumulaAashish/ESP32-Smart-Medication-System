// ============================================================
// SMART MEDICATION MANAGEMENT AND CAREGIVER MONITORING SYSTEM
// VERSION 2.5 - V2.4 + LOCAL DOSE SCHEDULING
// ESP32 DEVKIT V1 - 30 PIN
// ============================================================

#include "secrets.h"  // Copy secrets.example.h to secrets.h and configure locally.
#define BLYNK_PRINT Serial

#include <Arduino.h>
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include <RTClib.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Servo.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Preferences.h>
#include <math.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"

// ============================================================
// WIFI CONFIGURATION
// ============================================================

char ssid[] = WIFI_SSID;
char pass[] = WIFI_PASSWORD;

// ============================================================
// HARDWARE CONFIGURATION
// ============================================================

#define SDA_PIN       21
#define SCL_PIN       22
#define SERVO_PIN     18
#define BUZZER_PIN    26
#define IR_PIN        34
#define BUTTON_PIN    27
#define TEMP_PIN       4

#define LCD_ADDRESS 0x27

#define SERVO_CLOSED 0
#define SERVO_OPEN   90
#define IR_ACTIVE    LOW

// ============================================================
// MEDICATION CONFIGURATION
// ============================================================

const uint32_t DISPENSE_TIME = 1500;
const uint32_t PILL_TIMEOUT = 5000;
const uint32_t CONFIRM_TIMEOUT = 60000;

const int doseCount = 6;
struct DoseSlot { uint8_t hour, minute, enabled; };
struct ScheduleRecord {
  uint32_t magic;
  DoseSlot slots[doseCount];
};
static const uint32_t SCHEDULE_MAGIC = 0x4D454431UL;
static const char* SCHEDULE_KEY = "schedule_v1";
ScheduleRecord scheduleRecord = { SCHEDULE_MAGIC, {
  {8, 0, 1}, {13, 0, 1}, {20, 0, 1},
  {0, 0, 0}, {0, 0, 0}, {0, 0, 0}
}};
bool scheduleOK = false;

enum ScheduleMenuStage { MENU_CLOSED, MENU_SLOT, MENU_ENABLE, MENU_HOUR,
                         MENU_MINUTE, MENU_SAVE, MENU_NOTICE };
ScheduleMenuStage scheduleMenu = MENU_CLOSED;
uint8_t selectedDose = 0;
DoseSlot draftDose = {0, 0, 0};
uint32_t menuActivity = 0, menuNoticeAt = 0, menuTapAt = 0;
bool menuTapPending = false;
String menuNotice1, menuNotice2;
const uint32_t MENU_TIMEOUT = 60000UL;
const uint32_t DOUBLE_PRESS_WINDOW = 350UL;

// Demonstration thresholds only
const int HR_MIN = 60;
const int HR_MAX = 100;
const int SPO2_MIN = 95;
const float TEMP_MAX = 38.0;

// ============================================================
// MAX30102 CONFIGURATION
// ============================================================


const int UPDATE_SAMPLES = 25;
const int FILTER_SIZE = 5;

const uint32_t FINGER_ON = 10000;
const uint32_t FINGER_OFF = 7000;

const uint32_t SETTLE_TIME = 5000;
const uint32_t MIN_MEASUREMENT_TIME = 30000UL;
const uint32_t READING_TIMEOUT = 3500;

const float MIN_PI = 0.05;
const float MAX_PI = 20.0;
const float MIN_CORRELATION = 0.40;

const uint32_t ADC_CLIP = 250000;

const float FILTER_ALPHA = 0.35;

uint8_t ledBrightness = 40; // Lower fixed current for this module; reference example uses 60.

const uint8_t LED_MIN = 30;
const uint8_t LED_MAX = 120;

// ============================================================
// HARDWARE OBJECTS
// ============================================================

RTC_DS3231 rtc;
LiquidCrystal_I2C lcd(LCD_ADDRESS, 16, 2);

Servo dispenser;

OneWire oneWire(TEMP_PIN);
DallasTemperature tempSensor(&oneWire);

MAX30105 particleSensor;

Preferences preferences;
BlynkTimer timer;

// ============================================================
// SYSTEM VARIABLES
// ============================================================

bool rtcOK = false;
bool lcdOK = false;
bool maxOK = false;
bool storageOK = false;

bool pillDetected = false;
bool intakeConfirmed = false;
bool temperatureValid = false;

float temperature = 0;

String medicationStatus = "System Ready";
String vitalsStatus = "Place Finger";

uint32_t lastWiFiAttempt = 0;
uint32_t lastBlynkAttempt = 0;
uint32_t lastVitalsAlert = 0;

bool tempPending = false;
uint32_t tempRequestTime = 0;
uint32_t lastTempCycle = 0;

// ============================================================
// MAX30102 VARIABLES
// ============================================================

uint32_t irBuffer[BUFFER_SIZE];
uint32_t redBuffer[BUFFER_SIZE];

uint32_t algorithmIR[BUFFER_SIZE];
uint32_t algorithmRED[BUFFER_SIZE];

int bufferPosition = 0;
int bufferCount = 0;
int newSamples = 0;

bool fingerDetected = false;
bool hrValid = false;
bool spo2Valid = false;

int32_t rawHR = 0;
int32_t rawSpO2 = 0;

int32_t acceptedRawHR = 0, acceptedRawSpO2 = 0;
int8_t algorithmHRValid = 0;
int8_t algorithmSpO2Valid = 0;

float filteredHR = 0;
float filteredSpO2 = 0;

float hrHistory[FILTER_SIZE];
float spo2History[FILTER_SIZE];

int hrHistoryCount = 0;
int spo2HistoryCount = 0;

int hrHistoryPosition = 0;
int spo2HistoryPosition = 0;

float perfusionIndex = 0;
float signalCorrelation = 0;

uint32_t meanIR = 0;
uint32_t meanRed = 0;

uint32_t fingerStart = 0;
uint32_t lastSampleTime = 0;
uint32_t lastSensorPoll = 0;
uint32_t liveIR = 0, liveRED = 0;
uint8_t fingerOnCount = 0, fingerOffCount = 0;
uint32_t fifoErrors = 0;
uint32_t lastValidHR = 0;
uint32_t lastValidSpO2 = 0;
uint32_t lastLEDAdjustment = 0;

uint8_t displayMode = 0;
uint32_t goodSamples = 0;
int consecutiveHR = 0;
int consecutiveSpO2 = 0;

uint32_t measurementSequence = 0;
uint32_t evaluatedSequence = 0;

// ============================================================
// MEDICATION STATE MACHINE
// ============================================================

enum MedicationState {
  IDLE,
  DISPENSING,
  WAITING_FOR_PILL,
  WAITING_FOR_CONFIRMATION,
  CONFIRMED,
  MISSED,
  DISPENSE_ERROR
};

MedicationState state = IDLE;

uint32_t stateStart = 0;
uint32_t lastBuzzerToggle = 0;

bool buzzerState = false;
bool testDose = false;

// ============================================================
// BLYNK EVENT QUEUE
// ============================================================

const char* eventCodes[] = {
  "medication_reminder",
  "missed_medication",
  "abnormal_vitals",
  "dispense_failure"
};

String pendingEvents[4];

// All Blynk calls run on one network task. No Wire, servo, or LCD access there.
// Fixed-size, trivially copyable messages are safe to send through FreeRTOS queues.
struct CloudSnapshot {
  uint32_t capturedAt;
  int hr, spo2, pill, confirmed;
  float temp;
  char medication[64], time[16], vitals[112], nextDose[32];
};
struct CloudEvent { uint8_t index; char message[160]; };
struct CloudCommand { uint32_t receivedAt; };
QueueHandle_t cloudSnapshots = nullptr, cloudEvents = nullptr, cloudCommands = nullptr;
std::atomic<bool> cloudOnline(false);
std::atomic<bool> cloudPaused(false);

void cloudTask(void* parameter);


// ============================================================
// LCD FUNCTIONS
// ============================================================

void displayMessage(String line1, String line2) {

  if (!lcdOK) return;

  line1 = line1.substring(0, 16);
  line2 = line2.substring(0, 16);

  while (line1.length() < 16) line1 += " ";
  while (line2.length() < 16) line2 += " ";

  static String previous1, previous2;
  if (line1 == previous1 && line2 == previous2) return;
  previous1 = line1; previous2 = line2;
  lcd.setCursor(0, 0);
  lcd.print(line1);

  lcd.setCursor(0, 1);
  lcd.print(line2);
}

// ============================================================
// CLOUD NOTIFICATIONS
// ============================================================

void sendEvent(int index, String message) {

  Serial.print("EVENT: ");
  Serial.println(message);

  if (index < 0 || index > 3) return;

  pendingEvents[index] = message;
}

void flushPendingEvents() {
  if (!cloudEvents || state == DISPENSING || state == WAITING_FOR_PILL) return;
  for (int i = 0; i < 4; i++) {
    if (!pendingEvents[i].length()) continue;
    CloudEvent event = {};
    event.index = i;
    pendingEvents[i].toCharArray(event.message, sizeof(event.message));
    if (xQueueSend(cloudEvents, &event, 0) == pdTRUE) pendingEvents[i] = "";
    return;
  }
}

void setMedicationStatus(String status) {

  medicationStatus = status;

  Serial.print("Medication: ");
  Serial.println(status);
}

// ============================================================
// BUZZER CONTROL
// ============================================================

void stopBuzzer() {

  digitalWrite(BUZZER_PIN, LOW);
  buzzerState = false;
}

void updateBuzzer() {

  bool alarmRequired =
    state == DISPENSING ||
    state == WAITING_FOR_PILL ||
    state == WAITING_FOR_CONFIRMATION;

  if (!alarmRequired) {
    stopBuzzer();
    return;
  }

  if (millis() - lastBuzzerToggle >= 500) {

    lastBuzzerToggle = millis();

    buzzerState = !buzzerState;

    digitalWrite(
      BUZZER_PIN,
      buzzerState ? HIGH : LOW
    );
  }
}

// ============================================================
// RTC FUNCTIONS
// ============================================================

uint32_t getDateKey(DateTime now) {

  return now.year() * 10000UL +
         now.month() * 100UL +
         now.day();
}

String getCurrentTime() {

  if (!rtcOK) return "RTC ERROR";

  DateTime now = rtc.now();

  char buffer[12];

  snprintf(
    buffer,
    sizeof(buffer),
    "%02d:%02d:%02d",
    now.hour(),
    now.minute(),
    now.second()
  );

  return String(buffer);
}

// Schedule record validation: a single NVS blob avoids partial multi-key edits.
bool validScheduleRecord(const ScheduleRecord& record) {
  if (record.magic != SCHEDULE_MAGIC) return false;
  for (int i = 0; i < doseCount; ++i) {
    const DoseSlot& a = record.slots[i];
    if (a.hour > 23 || a.minute > 59 || a.enabled > 1) return false;
    if (!a.enabled) continue;
    for (int j = 0; j < i; ++j) {
      const DoseSlot& b = record.slots[j];
      if (b.enabled && a.hour == b.hour && a.minute == b.minute) return false;
    }
  }
  return true;
}

void loadDoseSchedule() {
  scheduleOK = false;
  if (!storageOK) return;
  if (!preferences.isKey(SCHEDULE_KEY)) {
    // First use: persist the original three schedules and three disabled slots.
    scheduleOK = preferences.putBytes(SCHEDULE_KEY, &scheduleRecord,
                                      sizeof(scheduleRecord)) == sizeof(scheduleRecord);
  } else {
    ScheduleRecord loaded = {};
    if (preferences.getBytesLength(SCHEDULE_KEY) == sizeof(loaded) &&
        preferences.getBytes(SCHEDULE_KEY, &loaded, sizeof(loaded)) == sizeof(loaded) &&
        validScheduleRecord(loaded)) {
      scheduleRecord = loaded;
      scheduleOK = true;
    }
  }
  Serial.println(scheduleOK ? "Dose schedule: PASS" : "Dose schedule: ERROR - automatic doses blocked");
}

uint32_t lastDoseDate(int slot) {
  char key[12];
  snprintf(key, sizeof(key), "dose%d", slot);
  return preferences.getUInt(key, 0);
}

String getNextDose() {
  if (!rtcOK) return "RTC ERROR";
  if (!scheduleOK) return "Schedule Error";
  DateTime now = rtc.now();
  uint32_t today = getDateKey(now);
  int currentMinute = now.hour() * 60 + now.minute();
  int nextToday = 1440, earliest = 1440;
  for (int i = 0; i < doseCount; ++i) {
    const DoseSlot& slot = scheduleRecord.slots[i];
    if (!slot.enabled) continue;
    int minute = slot.hour * 60 + slot.minute;
    if (minute < earliest) earliest = minute;
    if (minute > currentMinute && minute < nextToday && lastDoseDate(i) < today)
      nextToday = minute;
  }
  if (earliest == 1440) return "No doses enabled";
  bool todayFound = nextToday < 1440;
  int minute = todayFound ? nextToday : earliest;
  char buffer[24];
  snprintf(buffer, sizeof(buffer), "%02d:%02d %s", minute / 60, minute % 60,
           todayFound ? "Today" : "Tomorrow");
  return String(buffer);
}

// ============================================================
// FILTER FUNCTIONS
// ============================================================

float medianValue(float* values, int count) {

  if (count <= 0) return 0;

  float sorted[FILTER_SIZE];

  for (int i = 0; i < count; i++) {
    sorted[i] = values[i];
  }

  for (int i = 0; i < count - 1; i++) {

    for (int j = i + 1; j < count; j++) {

      if (sorted[j] < sorted[i]) {

        float temp = sorted[i];
        sorted[i] = sorted[j];
        sorted[j] = temp;
      }
    }
  }

  if (count % 2 == 0) {

    return (
      sorted[count / 2 - 1] +
      sorted[count / 2]
    ) / 2.0;
  }

  return sorted[count / 2];
}

void filterHeartRate(float value) {

  hrHistory[hrHistoryPosition] = value;

  hrHistoryPosition =
    (hrHistoryPosition + 1) % FILTER_SIZE;

  if (hrHistoryCount < FILTER_SIZE) {
    hrHistoryCount++;
  }

  float median =
    medianValue(hrHistory, hrHistoryCount);

  if (hrHistoryCount == 1) {

    filteredHR = median;

  } else {

    filteredHR =
      FILTER_ALPHA * median +
      (1.0 - FILTER_ALPHA) * filteredHR;
  }
}

void filterOxygen(float value) {

  spo2History[spo2HistoryPosition] = value;

  spo2HistoryPosition =
    (spo2HistoryPosition + 1) % FILTER_SIZE;

  if (spo2HistoryCount < FILTER_SIZE) {
    spo2HistoryCount++;
  }

  float median =
    medianValue(spo2History, spo2HistoryCount);

  if (spo2HistoryCount == 1) {

    filteredSpO2 = median;

  } else {

    filteredSpO2 =
      FILTER_ALPHA * median +
      (1.0 - FILTER_ALPHA) * filteredSpO2;
  }
}

// ============================================================
// RESET MAX30102 MEASUREMENTS
// ============================================================

void invalidateHR() {

  hrValid = false;
  acceptedRawHR = 0;
  consecutiveHR = 0;
  hrHistoryCount = 0;
  hrHistoryPosition = 0;
  filteredHR = 0;
}

void invalidateSpO2() {

  spo2Valid = false;
  acceptedRawSpO2 = 0;
  consecutiveSpO2 = 0;
  spo2HistoryCount = 0;
  spo2HistoryPosition = 0;
  filteredSpO2 = 0;
}

void resetMeasurement() {

  goodSamples = 0;
  bufferPosition = 0;
  bufferCount = 0;
  newSamples = 0;

  invalidateHR();
  invalidateSpO2();

  perfusionIndex = 0;
  signalCorrelation = 0;

  rawHR = 0;
  rawSpO2 = 0;

  algorithmHRValid = 0;
  algorithmSpO2Valid = 0;
}

void resetOpticalSession() {

  resetMeasurement();

  fingerDetected = false;
  fingerStart = 0;
  fingerOnCount = fingerOffCount = 0;
  meanIR = meanRed = 0;

  vitalsStatus = "Place Finger";
}

// Drop only a corrupt/non-contiguous algorithm window, not the contact session.
void resetOpticalWindow() {
  uint32_t collected = goodSamples;
  resetMeasurement();
  goodSamples = collected;
  vitalsStatus = fingerDetected ? "Rebuilding Data" : "Place Finger";
}

// ============================================================
// SIGNAL QUALITY ASSESSMENT
// ============================================================

bool checkSignalQuality() {

  uint32_t minIR = UINT32_MAX;
  uint32_t maxIR = 0;

  uint64_t sumIR = 0;
  uint64_t sumRed = 0;

  int clippedSamples = 0;

  for (int i = 0; i < BUFFER_SIZE; i++) {

    uint32_t ir = algorithmIR[i];
    uint32_t red = algorithmRED[i];

    sumIR += ir;
    sumRed += red;

    if (ir < minIR) minIR = ir;
    if (ir > maxIR) maxIR = ir;

    if (ir >= ADC_CLIP ||
        red >= ADC_CLIP) {

      clippedSamples++;
    }
  }

  meanIR = sumIR / BUFFER_SIZE;
  meanRed = sumRed / BUFFER_SIZE;

  if (meanIR == 0 || meanRed == 0) {
    return false;
  }

  // Estimated peak-to-peak perfusion metric.
  perfusionIndex =
    100.0f * (maxIR - minIR) / meanIR;

  double covariance = 0;
  double varianceIR = 0;
  double varianceRed = 0;

  for (int i = 0; i < BUFFER_SIZE; i++) {

    double irAC =
      (double)algorithmIR[i] - meanIR;

    double redAC =
      (double)algorithmRED[i] - meanRed;

    covariance += irAC * redAC;

    varianceIR += irAC * irAC;
    varianceRed += redAC * redAC;
  }

  double denominator =
    sqrt(varianceIR * varianceRed);

  signalCorrelation =
    denominator > 0
      ? covariance / denominator
      : 0;

  if (clippedSamples > 0) {
    vitalsStatus = "Signal Clipped";
    return false;
  }

  if (meanIR < FINGER_OFF) {
    vitalsStatus = "Weak Signal";
    return false;
  }

  if (perfusionIndex < MIN_PI) {
    vitalsStatus = "Weak Pulse";
    return false;
  }

  if (perfusionIndex > MAX_PI) {
    vitalsStatus = "Keep Finger Still";
    return false;
  }

  if (signalCorrelation < MIN_CORRELATION) {
    vitalsStatus = "Unstable Signal";
    return false;
  }

  return true;
}

// ============================================================
// ADAPTIVE LED BRIGHTNESS
// ============================================================

// ============================================================
// MAX30102 CALCULATION ENGINE
// ============================================================

void calculateVitals() {
  if (bufferCount < BUFFER_SIZE) return;
  // SparkFun Example8: 100 contiguous pairs at 25 Hz, 25 new pairs per result.
  // https://github.com/sparkfun/SparkFun_MAX3010x_Sensor_Library/tree/master/examples/Example8_SPO2
  for (int i = 0; i < BUFFER_SIZE; i++) {
    int index = (bufferPosition + i) % BUFFER_SIZE;
    algorithmIR[i] = irBuffer[index];
    algorithmRED[i] = redBuffer[index];
  }
  // Retain quality diagnostics, not the former combined PI/correlation gate.
  checkSignalQuality();
  bool clipped = false;
  for (int i = 0; i < BUFFER_SIZE; i++) {
    if (algorithmIR[i] >= ADC_CLIP || algorithmRED[i] >= ADC_CLIP) clipped = true;
  }
  algorithmHRValid = algorithmSpO2Valid = 0;
  rawHR = rawSpO2 = -999;
  if (!clipped) {
    maxim_heart_rate_and_oxygen_saturation(algorithmIR, BUFFER_SIZE,
      algorithmRED, &rawSpO2, &algorithmSpO2Valid, &rawHR, &algorithmHRValid);
  }
  uint32_t now = millis();
  bool ready = now - fingerStart >= MIN_MEASUREMENT_TIME && goodSamples >= 500;
  bool acceptHR = algorithmHRValid && rawHR >= 30 && rawHR <= 220;
  bool acceptSpO2 = algorithmSpO2Valid && rawSpO2 > 0 && rawSpO2 <= 100;
  // Keep a recent, valid estimate through an occasional invalid window (max 3.5 s).
  // No publication before the initial measurement period; clear on contact loss.
  if (clipped) {
    invalidateHR();
    invalidateSpO2();
  } else {
    if (acceptHR) {
      if (hrHistoryCount && now - lastValidHR > READING_TIMEOUT) invalidateHR();
      filterHeartRate(rawHR);
      acceptedRawHR = rawHR;
      lastValidHR = now;
    } else if (now - lastValidHR > READING_TIMEOUT) invalidateHR();
    if (acceptSpO2) {
      if (spo2HistoryCount && now - lastValidSpO2 > READING_TIMEOUT) invalidateSpO2();
      filterOxygen(rawSpO2);
      acceptedRawSpO2 = rawSpO2;
      lastValidSpO2 = now;
    } else if (now - lastValidSpO2 > READING_TIMEOUT) invalidateSpO2();
  }
  hrValid = ready && !clipped && hrHistoryCount > 0 && now - lastValidHR <= READING_TIMEOUT;
  spo2Valid = ready && !clipped && spo2HistoryCount > 0 && now - lastValidSpO2 <= READING_TIMEOUT;
  if ((hrValid && acceptHR) || (spo2Valid && acceptSpO2)) measurementSequence++;
  if (clipped) vitalsStatus = "Signal Clipped";
  else if (!ready) vitalsStatus = "Measuring...";
  else if (hrValid && spo2Valid) vitalsStatus = "Sensor Estimate";
  else if (hrValid || spo2Valid) vitalsStatus = "Partial Reading";
  else vitalsStatus = "Keep Finger Still";
  Serial.printf("PPG IR:%lu RED:%lu PI:%.2f%% CORR:%.2f LED:%u\n",
    (unsigned long)meanIR, (unsigned long)meanRed, perfusionIndex,
    signalCorrelation, ledBrightness);
  Serial.printf("HR:%ld HRvalid:%d SpO2:%ld SpO2valid:%d | Published HR:%d SpO2:%d | Elapsed:%lus\n",
    (long)rawHR, algorithmHRValid, (long)rawSpO2, algorithmSpO2Valid,
    hrValid, spo2Valid, (unsigned long)((now - fingerStart)/1000));
}

// ============================================================
// CONTINUOUS MAX30102 SAMPLING
// ============================================================

void processOpticalSample(uint32_t red, uint32_t ir) {
  uint32_t now = millis();
  lastSampleTime = now;
  liveIR = ir;
  liveRED = red;
  if (!fingerDetected) {
    fingerOnCount = ir >= FINGER_ON ? fingerOnCount + 1 : 0;
    if (fingerOnCount < 5) { vitalsStatus = "Place Finger"; return; }
    fingerDetected = true;
    fingerOffCount = 0;
    resetMeasurement();
    fingerStart = now;
    vitalsStatus = "Stabilizing";
    Serial.println("Finger detected: new 30s session");
  }
  if (ir < FINGER_OFF) {
    if (fingerOffCount == 0) resetOpticalWindow();
    vitalsStatus = "Check Contact";
    // 10 consecutive low samples (~400 ms), rather than a single low sample.
    if (++fingerOffCount >= 10) {
      resetOpticalSession();
      Serial.println("Finger removed: session cleared");
    }
    return;
  }
  if (fingerOffCount) vitalsStatus = "Rebuilding Data";
  fingerOffCount = 0;
  if (now - fingerStart < SETTLE_TIME) {
    vitalsStatus = "Stabilizing";
    return;
  }
  if (goodSamples < 1000000UL) goodSamples++;
  irBuffer[bufferPosition] = ir;
  redBuffer[bufferPosition] = red;
  bufferPosition = (bufferPosition + 1) % BUFFER_SIZE;
  if (bufferCount < BUFFER_SIZE) bufferCount++;
  newSamples++;
  if (bufferCount == BUFFER_SIZE && newSamples >= UPDATE_SAMPLES) {
    newSamples = 0;
    calculateVitals();
  }
}

void updateVitals() {
  if (!maxOK) return;
  uint32_t now = millis();
  if (now - lastSensorPoll < 5) return;
  uint32_t gap = now - lastSensorPoll;
  lastSensorPoll = now;
  uint16_t count = particleSensor.check();
  // SparkFun's four-slot software ring cannot distinguish a full ring from empty.
  // Drop ambiguous batches; a long gap alone does not imply finger removal.
  if (count >= 4 || (gap >= 1000 && count > 0)) {
    while (particleSensor.available()) particleSensor.nextSample();
    particleSensor.clearFIFO();
    resetOpticalWindow();
    fifoErrors++;
    fingerOnCount = fingerOffCount = 0;
    // A returned batch proves communication, but not actual current finger contact.
    lastSampleTime = now;
  } else {
    while (particleSensor.available()) {
      uint32_t red = particleSensor.getFIFORed();
      uint32_t ir = particleSensor.getFIFOIR();
      particleSensor.nextSample();
      processOpticalSample(red, ir);
    }
  }
  if (millis() - lastSampleTime > 1000) {
    if (fingerDetected || bufferCount) resetOpticalSession();
    vitalsStatus = "Sensor Timeout";
  }
  if (hrValid && millis() - lastValidHR > READING_TIMEOUT) invalidateHR();
  if (spo2Valid && millis() - lastValidSpO2 > READING_TIMEOUT) invalidateSpO2();
  static uint32_t debugAt = 0;
  if (millis() - debugAt >= 1000) {
    debugAt = millis();
    Serial.printf("LIVE IR:%lu RED:%lu Buffer:%d Finger:%d FIFO errors:%lu Cloud:%d HR:%d SpO2:%d Status:%s\n",
      (unsigned long)liveIR, (unsigned long)liveRED, bufferCount, fingerDetected,
      (unsigned long)fifoErrors, cloudOnline.load(), hrValid ? (int)round(filteredHR) : 0,
      spo2Valid ? (int)round(filteredSpO2) : 0, vitalsStatus.c_str());
  }
}

// ============================================================
// DS18B20 NON-BLOCKING TEMPERATURE MONITORING
// ============================================================

void updateTemperature() {

  uint32_t now = millis();

  if (!tempPending &&
      now - lastTempCycle >= 2000) {

    tempSensor.requestTemperatures();

    tempRequestTime = now;

    tempPending = true;
  }

  if (tempPending &&
      now - tempRequestTime >= 750) {

    float reading =
      tempSensor.getTempCByIndex(0);

    temperatureValid =
      reading != DEVICE_DISCONNECTED_C &&
      reading >= -55.0 &&
      reading <= 125.0 &&
      reading != 85.0;

    if (temperatureValid) {

      temperature = reading;

    } else {

      Serial.println("Temperature sensor invalid");
    }

    tempPending = false;
    lastTempCycle = now;
  }
}

// ============================================================
// VITALS ALERT ENGINE
// ============================================================

void checkVitalsAlerts() {

  static int opticalAbnormalCount = 0;
  static int tempAbnormalCount = 0;

  bool newMeasurement =
    measurementSequence != evaluatedSequence;

  if (newMeasurement) {

    evaluatedSequence = measurementSequence;

    // Use accepted raw values for alerts rather
    // than heavily smoothed display values.

    bool opticalAbnormal =
      (hrValid &&
        (acceptedRawHR < HR_MIN || acceptedRawHR > HR_MAX)) ||
      (spo2Valid && acceptedRawSpO2 < SPO2_MIN);

    if (opticalAbnormal) {

      opticalAbnormalCount++;

    } else {

      opticalAbnormalCount = 0;
    }

  }

  if (!fingerDetected ||
      (!hrValid && !spo2Valid)) {

    opticalAbnormalCount = 0;
  }

  if (temperatureValid &&
      temperature > TEMP_MAX) {

    tempAbnormalCount++;

  } else {

    tempAbnormalCount = 0;
  }

  bool opticalAlert = opticalAbnormalCount >= 3;
  bool tempAlert = tempAbnormalCount >= 3;

  if (!opticalAlert && !tempAlert) return;

  if (lastVitalsAlert != 0 &&
      millis() - lastVitalsAlert < 300000UL) {

    return;
  }

  String message = "Demo sensor alert: ";

  if (opticalAlert && hrValid &&
      (acceptedRawHR < HR_MIN || acceptedRawHR > HR_MAX)) {

    message += "HR ";
    message += String(acceptedRawHR);
    message += " BPM. ";
  }

  if (opticalAlert && spo2Valid &&
      acceptedRawSpO2 < SPO2_MIN) {

    message += "SpO2 ";
    message += String(acceptedRawSpO2);
    message += "%. ";
  }

  if (tempAlert) {

    message += "Probe temp ";
    message += String(temperature, 1);
    message += " C.";
  }

  sendEvent(2, message);

  lastVitalsAlert = millis();

  opticalAbnormalCount = 0;
  tempAbnormalCount = 0;
}

// ============================================================
// LOCAL DOSE SCHEDULING MENU (GPIO27, non-blocking)
// ============================================================
void closeScheduleMenu() {
  scheduleMenu = MENU_CLOSED;
  menuTapPending = false;
}

void showScheduleNotice(const char* first, const char* second) {
  scheduleMenu = MENU_NOTICE;
  menuNotice1 = first;
  menuNotice2 = second;
  menuNoticeAt = millis();
  menuTapPending = false;
  displayMessage(menuNotice1, menuNotice2);
}

String formatDoseTime(const DoseSlot& slot) {
  char buf[6];
  snprintf(buf, sizeof(buf), "%02u:%02u", (unsigned)slot.hour, (unsigned)slot.minute);
  return String(buf);
}

void renderScheduleMenu() {
  String slotLabel = "Dose " + String(selectedDose + 1);
  String time = formatDoseTime(draftDose);
  switch (scheduleMenu) {
    case MENU_SLOT: {
      const DoseSlot& slot = scheduleRecord.slots[selectedDose];
      displayMessage("SELECT " + slotLabel, formatDoseTime(slot) + (slot.enabled ? " ON" : " OFF"));
      break;
    }
    case MENU_ENABLE: displayMessage(slotLabel + " ENABLE?", draftDose.enabled ? "ON  Hold=Next" : "OFF Hold=Next"); break;
    case MENU_HOUR: displayMessage(slotLabel + " SET HOUR", time + "  (HH)"); break;
    case MENU_MINUTE: displayMessage(slotLabel + " SET MIN", time + "  (MM)"); break;
    case MENU_SAVE: displayMessage("HOLD 2s TO SAVE", slotLabel + " " + (draftDose.enabled ? time : String("OFF"))); break;
    case MENU_NOTICE: displayMessage(menuNotice1, menuNotice2); break;
    default: break;
  }
}

void openScheduleMenu() {
  if (!rtcOK || !scheduleOK || !storageOK || !lcdOK) {
    showScheduleNotice("SETUP UNAVAILABLE", "Check RTC/NVS");
    return;
  }
  selectedDose = 0;
  draftDose = scheduleRecord.slots[0];
  menuActivity = millis();
  menuTapPending = false;
  scheduleMenu = MENU_SLOT;
  renderScheduleMenu();
}

void saveScheduleDraft() {
  if (state != IDLE || !rtcOK || !scheduleOK || !storageOK || rtc.lostPower()) {
    showScheduleNotice("SAVE BLOCKED", "Check RTC/NVS");
    return;
  }
  const DoseSlot& old = scheduleRecord.slots[selectedDose];
  if (old.hour == draftDose.hour && old.minute == draftDose.minute && old.enabled == draftDose.enabled) {
    showScheduleNotice("NO CHANGES", "Schedule kept");
    return;
  }
  ScheduleRecord candidate = scheduleRecord;
  candidate.slots[selectedDose] = draftDose;
  if (!validScheduleRecord(candidate)) {
    showScheduleNotice("DUPLICATE TIME", "Not saved");
    return;
  }
  DateTime now = rtc.now();
  // Never let saving an enabled schedule cause an immediate dispense.
  if ((old.enabled && old.hour == now.hour() && old.minute == now.minute()) ||
      (draftDose.enabled && draftDose.hour == now.hour() && draftDose.minute == now.minute())) {
    showScheduleNotice("TIME IS NOW", "Choose later");
    return;
  }
  // Keep all original dose0..dose5 attempt records. An edited slot that
  // already attempted today cannot automatically dispense again today.
  if (preferences.putBytes(SCHEDULE_KEY, &candidate, sizeof(candidate)) != sizeof(candidate)) {
    scheduleOK = false; // Fail closed on uncertain storage state.
    showScheduleNotice("STORAGE ERROR", "Doses blocked");
    sendEvent(3, "Dose schedule save failed; automatic doses blocked");
    return;
  }
  scheduleRecord = candidate;
  Serial.printf("Schedule saved: slot %u %02u:%02u enabled=%u\n", (unsigned)(selectedDose+1),
                (unsigned)draftDose.hour, (unsigned)draftDose.minute, (unsigned)draftDose.enabled);
  bool alreadyAttempted = lastDoseDate(selectedDose) >= getDateKey(now);
  bool laterToday = draftDose.hour * 60 + draftDose.minute > now.hour() * 60 + now.minute();
  showScheduleNotice("SCHEDULE SAVED", !draftDose.enabled ? "Dose disabled" :
                     (alreadyAttempted || !laterToday ? "Starts tomorrow" : "Starts today"));
}

void scheduleSinglePress() {
  menuActivity = millis();
  switch (scheduleMenu) {
    case MENU_SLOT: selectedDose = (selectedDose + 1) % doseCount; draftDose = scheduleRecord.slots[selectedDose]; break;
    case MENU_ENABLE: draftDose.enabled = !draftDose.enabled; break;
    case MENU_HOUR: draftDose.hour = (draftDose.hour + 1) % 24; break;
    case MENU_MINUTE: draftDose.minute = (draftDose.minute + 1) % 60; break;
    default: break;
  }
  renderScheduleMenu();
}

void scheduleAdvance(bool longPress) {
  menuActivity = millis();
  switch (scheduleMenu) {
    case MENU_SLOT: draftDose = scheduleRecord.slots[selectedDose]; scheduleMenu = MENU_ENABLE; break;
    case MENU_ENABLE: scheduleMenu = draftDose.enabled ? MENU_HOUR : MENU_SAVE; break;
    case MENU_HOUR: scheduleMenu = MENU_MINUTE; break;
    case MENU_MINUTE: scheduleMenu = MENU_SAVE; break;
    case MENU_SAVE: if (longPress) saveScheduleDraft(); break;
    case MENU_NOTICE: if (longPress) closeScheduleMenu(); break;
    default: break;
  }
  renderScheduleMenu();
}

// ============================================================
// MEDICATION DISPENSER
// ============================================================

void dispensingFailure(String reason) {

  dispenser.write(SERVO_CLOSED);

  state = DISPENSE_ERROR;
  stateStart = millis();

  stopBuzzer();

  setMedicationStatus("Dispense Failed");

  displayMessage(
    "DISPENSE FAILED",
    "Check Dispenser"
  );

  sendEvent(3, reason);
}

void startDispensing(bool manualTest) {

  if (state != IDLE) {

    Serial.println("Dispenser busy");

    return;
  }

  closeScheduleMenu(); // A dose always overrides unsaved menu edits.
  testDose = manualTest;

  pillDetected = false;
  intakeConfirmed = false;

  if (digitalRead(IR_PIN) == IR_ACTIVE) {

    dispensingFailure("IR sensor blocked");

    return;
  }

  state = DISPENSING;
  stateStart = millis();

  setMedicationStatus(
    manualTest
      ? "Test Dispensing"
      : "Dispensing"
  );

  displayMessage(
    "MEDICATION TIME",
    "Dispensing..."
  );

  if (!manualTest) {

    sendEvent(
      0,
      "Scheduled medication reminder"
    );
  }

  dispenser.write(SERVO_OPEN);
}

void confirmMedication() {

  if (state != WAITING_FOR_CONFIRMATION) {
    return;
  }

  intakeConfirmed = true;

  state = CONFIRMED;
  stateStart = millis();

  stopBuzzer();

  setMedicationStatus(
    "Intake Acknowledged"
  );

  displayMessage(
    "DOSE CONFIRMED",
    "Thank You!"
  );
}

void updateMedication() {

  uint32_t now = millis();

  switch (state) {

    case IDLE:
      break;

    case DISPENSING:

      if (digitalRead(IR_PIN) == IR_ACTIVE) {
        pillDetected = true;
      }

      // Close immediately when an object is detected,
      // or when the maximum opening time expires.

      if (pillDetected ||
          now - stateStart >= DISPENSE_TIME) {

        dispenser.write(SERVO_CLOSED);

        state = WAITING_FOR_PILL;
        stateStart = now;

        setMedicationStatus("Checking Pill");
      }

      break;

    case WAITING_FOR_PILL:

      if (digitalRead(IR_PIN) == IR_ACTIVE) {
        pillDetected = true;
      }

      if (pillDetected) {

        state = WAITING_FOR_CONFIRMATION;
        stateStart = now;

        setMedicationStatus(
          "Awaiting Confirmation"
        );

        displayMessage(
          "PILL DISPENSED",
          "Press Button"
        );

      } else if (
        now - stateStart >= PILL_TIMEOUT
      ) {

        dispensingFailure(
          "No pill detected"
        );
      }

      break;

    case WAITING_FOR_CONFIRMATION:

      if (now - stateStart >= CONFIRM_TIMEOUT) {

        state = MISSED;
        stateStart = now;

        stopBuzzer();

        setMedicationStatus(
          "Dose Not Confirmed"
        );

        displayMessage(
          "DOSE UNCONFIRMED",
          "Caregiver Alert"
        );

        sendEvent(
          1,
          testDose
            ? "TEST: Dose not confirmed"
            : "Patient has not confirmed dose"
        );
      }

      break;

    case CONFIRMED:
    case MISSED:
    case DISPENSE_ERROR:

      if (now - stateStart >= 5000) {

        state = IDLE;
      }

      break;
  }
}

// ============================================================
// PUSH-BUTTON DEBOUNCE
// ============================================================

void checkButton() {
  static bool lastRaw = HIGH, stable = HIGH, navigation = false;
  static uint32_t changedAt = 0, pressedAt = 0;
  static bool secondTap = false;
  uint32_t now = millis();
  bool raw = digitalRead(BUTTON_PIN);
  if (raw != lastRaw) { lastRaw = raw; changedAt = now; }
  if (state != IDLE) {
    navigation = false;
    secondTap = false;
    closeScheduleMenu();
  }
  if (scheduleMenu == MENU_NOTICE && now - menuNoticeAt >= 3000UL) closeScheduleMenu();
  if (scheduleMenu != MENU_CLOSED && scheduleMenu != MENU_NOTICE &&
      stable == HIGH && !menuTapPending && now - menuActivity >= MENU_TIMEOUT) closeScheduleMenu();
  // A second press must begin during the double-click window. Do not fire
  // a pending single while that second press is being debounced or held.
  if (menuTapPending && stable == HIGH && raw == HIGH && now - menuTapAt >= DOUBLE_PRESS_WINDOW) {
    menuTapPending = false;
    scheduleSinglePress();
  }
  if (now - changedAt < 40 || raw == stable) return;
  stable = raw;
  if (stable == LOW) {
    pressedAt = now;
    navigation = state == IDLE;
    if (state == WAITING_FOR_CONFIRMATION) { confirmMedication(); return; }
    secondTap = navigation && scheduleMenu != MENU_CLOSED && menuTapPending &&
                changedAt - menuTapAt < DOUBLE_PRESS_WINDOW;
    if (secondTap) menuTapPending = false;
    else if (menuTapPending) { menuTapPending = false; scheduleSinglePress(); }
  } else if (navigation && state == IDLE) {
    uint32_t held = now - pressedAt;
    navigation = false;
    if (scheduleMenu == MENU_CLOSED) {
      if (held >= 2000 && displayMode == 4 && held < 5000) openScheduleMenu();
      else displayMode = held >= 2000 ? 0 : (displayMode + 1) % 6;
    } else if (held >= 5000) {
      showScheduleNotice("EDIT CANCELLED", "Not saved");
    } else if (held >= 2000) {
      menuTapPending = false;
      scheduleAdvance(true);
    } else if (secondTap) {
      scheduleAdvance(false);
    } else {
      menuTapPending = true;
      menuTapAt = now;
      menuActivity = now;
    }
    secondTap = false;
  }
}

// ============================================================
// RTC MEDICATION SCHEDULER
// ============================================================

void checkSchedule() {

  if (!rtcOK || !storageOK || !scheduleOK) return;

  if (rtc.lostPower()) {

    rtcOK = false;

    setMedicationStatus("RTC Time Invalid");

    return;
  }

  DateTime now = rtc.now();

  uint32_t today = getDateKey(now);

  for (int i = 0; i < doseCount; i++) {

    if (!scheduleRecord.slots[i].enabled ||
        now.hour() != scheduleRecord.slots[i].hour ||
        now.minute() != scheduleRecord.slots[i].minute) {

      continue;
    }

    char key[12];

    snprintf(
      key,
      sizeof(key),
      "dose%d",
      i
    );

    uint32_t lastDose =
      preferences.getUInt(key, 0);

    if (lastDose >= today) continue;

    if (state != IDLE) continue;

    // Record the attempt before moving the servo.
    // Prevent automatic duplicate dispensing.

    if (preferences.putUInt(key, today) !=
        sizeof(uint32_t)) {

      setMedicationStatus("Storage Error");

      sendEvent(
        3,
        "Dose blocked: storage failure"
      );

      return;
    }

    startDispensing(false);

    return;
  }
}

// ============================================================
// LCD HOME SCREEN
// ============================================================

void updateLCD() {
  if (state != IDLE) return;
  if (scheduleMenu != MENU_CLOSED) { renderScheduleMenu(); return; }
  String progress = !maxOK ? "Sensor Error" : !fingerDetected ? "Place Finger" :
    (millis() - fingerStart < 30000UL ? String("Wait: ") + String((30000UL - (millis()-fingerStart) + 999)/1000) + "s" : vitalsStatus);
  switch (displayMode) {
    case 0: {
      String date = "RTC unavailable";
      if (rtcOK) { DateTime n = rtc.now(); char buf[17]; snprintf(buf,sizeof(buf),"%02u/%02u/%04u",(unsigned)n.day(),(unsigned)n.month(),(unsigned)n.year()); date = buf; }
      displayMessage("Time: " + getCurrentTime(), date); break;
    }
    case 1: displayMessage("TEMPERATURE", temperatureValid ? "Temp: " + String(temperature,1) + " C" : "Sensor Error"); break;
    case 2: displayMessage(hrValid ? "HR: " + String(filteredHR,0) + " BPM" : "HEART RATE", hrValid ? "Sensor Estimate" : progress); break;
    case 3: displayMessage(spo2Valid ? "SpO2: " + String(filteredSpO2,0) + "%" : "OXYGEN LEVEL", spo2Valid ? "Sensor Estimate" : progress); break;
    case 4: displayMessage("NEXT MEDICATION", getNextDose()); break;
    case 5: displayMessage("SYSTEM STATUS", cloudOnline.load() ? "Cloud Online" : "Offline Mode"); break;
  }
}

// ============================================================
// BLYNK DASHBOARD
// ============================================================

void updateDashboard() {
  if (!cloudSnapshots) return;
  CloudSnapshot data = {};
  data.capturedAt = millis();
  data.hr = hrValid ? (int)round(filteredHR) : 0;
  data.spo2 = spo2Valid ? (int)round(filteredSpO2) : 0;
  data.temp = temperatureValid ? temperature : -55;
  data.pill = pillDetected ? 1 : 0;
  data.confirmed = intakeConfirmed ? 1 : 0;
  medicationStatus.toCharArray(data.medication, sizeof(data.medication));
  getCurrentTime().toCharArray(data.time, sizeof(data.time));
  getNextDose().toCharArray(data.nextDose, sizeof(data.nextDose));
  String status = vitalsStatus;
  if (fingerDetected && !hrValid) status += " | HR Invalid";
  if (fingerDetected && !spo2Valid) status += " | SpO2 Invalid";
  if (!temperatureValid) status += " | Temp Error";
  status.toCharArray(data.vitals, sizeof(data.vitals));
  xQueueOverwrite(cloudSnapshots, &data);
}

// ============================================================
// BLYNK REMOTE TEST BUTTON
// ============================================================

BLYNK_WRITE(V6) {
  if (param.asInt() == 1) {
    // Dummy-pill demonstration only; the local loop decides whether it is safe.
    if (cloudCommands && !cloudPaused.load()) {
      CloudCommand command = { millis() };
      xQueueOverwrite(cloudCommands, &command);
    }
    Blynk.virtualWrite(V6, 0);
  }
}

BLYNK_CONNECTED() {
  Serial.println("Blynk connected");
  // Never replay a stored remote dispense command.
  Blynk.virtualWrite(V6, 0);
}

// Only this task may call Blynk API or initiate WiFi reconnects.
void cloudTask(void* parameter) {
  (void)parameter;
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, pass);
  Blynk.config(BLYNK_AUTH_TOKEN);
  uint32_t lastConnect = millis() - 10000UL;
  uint32_t lastWifi = millis();
  uint32_t lastPublish = millis() - 2000UL;
  uint32_t lastEvent = millis();
  bool wasConnected = false;
  for (;;) {
    uint32_t now = millis();
    if (WiFi.status() != WL_CONNECTED) {
      if (Blynk.connected()) Blynk.disconnect();
      if (now - lastWifi >= 15000UL) {
        lastWifi = now;
        WiFi.reconnect();
      }
    } else {
      // Connect even while a finger is present; no optical work happens here.
      if (!Blynk.connected() && !cloudPaused.load() && now - lastConnect >= 10000UL) {
        lastConnect = now;
        Blynk.connect(500);
      }
      if (Blynk.connected()) Blynk.run();
    }
    bool online = WiFi.status() == WL_CONNECTED && Blynk.connected();
    cloudOnline.store(online);
    now = millis();
    if (online && (!wasConnected || now - lastPublish >= 2000UL)) {
      CloudSnapshot data = {};
      if (xQueuePeek(cloudSnapshots, &data, 0) == pdTRUE && millis() - data.capturedAt <= 6000UL) {
        // Never publish old queued optical values after a prolonged connection stall.
        Blynk.virtualWrite(V0, data.hr);
        Blynk.virtualWrite(V1, data.spo2);
        Blynk.virtualWrite(V2, data.temp);
        Blynk.virtualWrite(V3, data.medication);
        Blynk.virtualWrite(V4, data.pill);
        Blynk.virtualWrite(V5, data.confirmed);
        Blynk.virtualWrite(V7, data.time);
        Blynk.virtualWrite(V8, data.vitals);
        Blynk.virtualWrite(V9, data.nextDose);
        lastPublish = now;
      }
    }
    if (online && !cloudPaused.load() && now - lastEvent >= 2000UL) {
      CloudEvent event = {};
      if (xQueuePeek(cloudEvents, &event, 0) == pdTRUE) {
        Blynk.logEvent(eventCodes[event.index], event.message);
        if (Blynk.connected()) xQueueReceive(cloudEvents, &event, 0);
        lastEvent = now;
      }
    }
    wasConnected = online;
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ============================================================
// SERIAL MONITOR STATUS
// ============================================================

void printStatus() {

  Serial.println();
  Serial.println("================================");
  Serial.println(" SMART MEDICATION SYSTEM V2.5");
  Serial.println("================================");

  Serial.println("Time: " + getCurrentTime());
  Serial.println("Next Dose: " + getNextDose());

  Serial.println(
    "Medication: " + medicationStatus
  );

  Serial.print("Temperature: ");

  if (temperatureValid) {

    Serial.print(temperature, 2);
    Serial.println(" C");

  } else {

    Serial.println("Invalid");
  }

  Serial.print("Finger: ");
  Serial.println(
    fingerDetected ? "Detected" : "Not Detected"
  );

  Serial.print("Heart Rate: ");

  if (hrValid) {

    Serial.print(filteredHR, 1);
    Serial.println(" BPM");

  } else {

    Serial.println("Measuring/Invalid");
  }

  Serial.print("SpO2: ");

  if (spo2Valid) {

    Serial.print(filteredSpO2, 1);
    Serial.println(" %");

  } else {

    Serial.println("Measuring/Invalid");
  }

  Serial.print("Raw HR: ");
  Serial.println(rawHR);

  Serial.print("Raw SpO2: ");
  Serial.println(rawSpO2);

  Serial.print("Signal Quality: ");
  Serial.println(vitalsStatus);

  Serial.print("Perfusion Index: ");
  Serial.print(perfusionIndex, 3);
  Serial.println(" %");

  Serial.print("Signal Correlation: ");
  Serial.println(signalCorrelation, 3);

  Serial.print("Mean IR: ");
  Serial.println(meanIR);

  Serial.print("Mean RED: ");
  Serial.println(meanRed);

  Serial.print("LED Brightness: ");
  Serial.println(ledBrightness);

  Serial.print("IR Sensor: ");
  Serial.println(digitalRead(IR_PIN));

  Serial.print("WiFi: ");
  Serial.println(
    WiFi.status() == WL_CONNECTED
      ? "Connected"
      : "Offline"
  );

  Serial.print("Blynk: ");
  Serial.println(
    cloudOnline.load()
      ? "Connected"
      : "Offline"
  );

  Serial.println("================================");
}

// ============================================================
// SERIAL COMMANDS
// ============================================================

void handleSerial() {

  while (Serial.available()) {

    char command = Serial.read();

    switch (command) {

      case 'd':

        startDispensing(true);

        break;

      case 's':

        printStatus();

        break;

      case 'r':

        if (maxOK) {

          resetOpticalSession();

          particleSensor.clearFIFO();

          Serial.println(
            "Optical measurement reset"
          );
        }

        break;

      case 't':

        if (state == IDLE && rtc.begin()) {

          rtc.adjust(
            DateTime(F(__DATE__), F(__TIME__))
          );

          rtcOK = true;

          Serial.println(
            "RTC set to sketch compilation time"
          );
        }

        break;

      case '+':

        if (maxOK) {

          ledBrightness =
            min((int)LED_MAX,
                (int)ledBrightness + 5);

          particleSensor.setPulseAmplitudeRed(
            ledBrightness
          );

          particleSensor.setPulseAmplitudeIR(
            ledBrightness
          );

          particleSensor.clearFIFO();
          resetOpticalSession();

          lastLEDAdjustment = millis();

          Serial.print("LED: ");
          Serial.println(ledBrightness);
        }

        break;

      case '-':

        if (maxOK) {

          ledBrightness =
            max((int)LED_MIN,
                (int)ledBrightness - 5);

          particleSensor.setPulseAmplitudeRed(
            ledBrightness
          );

          particleSensor.setPulseAmplitudeIR(
            ledBrightness
          );

          particleSensor.clearFIFO();
          resetOpticalSession();

          lastLEDAdjustment = millis();

          Serial.print("LED: ");
          Serial.println(ledBrightness);
        }

        break;
    }
  }
}

// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);

  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(IR_PIN, INPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  digitalWrite(BUZZER_PIN, LOW);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  Serial.println();
  Serial.println("SMART MEDICATION SYSTEM V2.5");

  // LCD

  Wire.beginTransmission(LCD_ADDRESS);

  lcdOK = Wire.endTransmission() == 0;

  if (lcdOK) {

    lcd.init();
    lcd.backlight();
  }

  displayMessage(
    "SMART MEDICATION",
    "Initializing..."
  );

  Serial.println(
    lcdOK ? "LCD: PASS" : "LCD: FAIL"
  );

  // RTC

  rtcOK = rtc.begin();

  if (rtcOK && rtc.lostPower()) {

    // Require manual time setting using 't'.
    // Do not automatically dispense with invalid time.

    rtcOK = false;

    Serial.println(
      "RTC lost power. Send t to set time."
    );
  }

  Serial.println(
    rtcOK ? "RTC: PASS" : "RTC: CHECK"
  );

  // Persistent storage

  storageOK =
    preferences.begin("medication", false);

  Serial.println(
    storageOK
      ? "Storage: PASS"
      : "Storage: FAIL"
  );

  loadDoseSchedule();

  // Servo

  dispenser.setPeriodHertz(50);

  dispenser.attach(
    SERVO_PIN,
    1000,
    2000
  );

  dispenser.write(SERVO_CLOSED);

  // DS18B20

  tempSensor.begin();

  tempSensor.setResolution(12);
  tempSensor.setWaitForConversion(false);

  Serial.print("Temperature devices: ");
  Serial.println(tempSensor.getDeviceCount());

  // MAX30102

  maxOK = particleSensor.begin(
    Wire,
    I2C_SPEED_STANDARD
  );

  if (maxOK) {

    particleSensor.setup(
      ledBrightness,
      4,       // Hardware sample averaging
      2,       // Red and IR LEDs
      100,     // Hardware sampling rate
      411,     // Pulse width
      4096     // ADC range
    );

    particleSensor.setPulseAmplitudeRed(
      ledBrightness
    );

    particleSensor.setPulseAmplitudeIR(
      ledBrightness
    );

    particleSensor.setPulseAmplitudeGreen(0);
    particleSensor.enableFIFORollover();

    particleSensor.clearFIFO();

    lastSampleTime = lastSensorPoll = millis();

    Serial.println("MAX30102: PASS");

    Serial.println(
      "Effective sampling: 25 Hz"
    );

  } else {

    vitalsStatus = "MAX30102 Error";

    Serial.println("MAX30102: FAIL");
  }

  // Cloud task: keep all I2C and medication logic on the Arduino loop core.
  cloudSnapshots = xQueueCreate(1, sizeof(CloudSnapshot));
  cloudEvents = xQueueCreate(12, sizeof(CloudEvent));
  cloudCommands = xQueueCreate(1, sizeof(CloudCommand));
  if (cloudSnapshots && cloudEvents && cloudCommands) {
    if (xTaskCreatePinnedToCore(cloudTask, "medCloud", 8192, nullptr, 1, nullptr, 0) != pdPASS) {
      Serial.println("Cloud task creation failed; offline mode");
    }
  } else {
    Serial.println("Cloud queues unavailable; offline mode");
  }

  // Scheduled tasks

  timer.setInterval(1000L, checkSchedule);
  timer.setInterval(1000L, updateDashboard);
  timer.setInterval(500L, updateLCD);
  timer.setInterval(2000L, checkVitalsAlerts);
  // Full status is available on demand with serial command s.
  timer.setInterval(2000L, flushPendingEvents);

  displayMessage(
    "SYSTEM READY",
    "Place Finger"
  );

  Serial.println();
  Serial.println("SYSTEM READY");

  Serial.println("Dose setup: NEXT MEDICATION screen, hold button 2s, release");
  Serial.println("Commands:");
  Serial.println("d = Test dispense");
  Serial.println("s = System status");
  Serial.println("r = Reset optical measurement");
  Serial.println("t = Set RTC compile time");
  Serial.println("+ = Increase LED brightness");
  Serial.println("- = Decrease LED brightness");
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {
  updateMedication();
  checkButton();
  updateBuzzer();
  updateVitals();
  updateTemperature();
  handleSerial();
  cloudPaused.store(state == DISPENSING || state == WAITING_FOR_PILL);
  CloudCommand command = {};
  if (cloudCommands && xQueueReceive(cloudCommands, &command, 0) == pdTRUE) {
    if (state == IDLE && millis() - command.receivedAt <= 2000UL) startDispensing(true);
    else Serial.println("Remote test ignored: busy or expired");
  }
  updateMedication();
  cloudPaused.store(state == DISPENSING || state == WAITING_FOR_PILL);
  updateVitals();
  timer.run();
  updateVitals();
  delay(1);
}