/*
  ============================================================================
  IoT Food Spoilage Monitor - ESP32 - Fixed Healthy-Reference Firmware V1.0
  ============================================================================
  PURPOSE
    Sensor acquisition, fixed-reference monitoring and POSSIBLE QUALITY CHANGE
    detection for a controlled healthy-potato experiment.
    This is NOT a validated food-safety device. MQ-135 values are RAW ADC
    COUNTS (0-4095) of an UNCALIBRATED module. No ppm is ever computed.

  DETECTION ALGORITHM (engineering rules, NOT scientifically validated)
    1. CONDITIONING : MQ-135 heater runs for CONDITIONING_DURATION_SEC of
       powered, valid-reading time. If ESP32 reboots during conditioning,
       the full interval restarts because heater power during the outage
       cannot be verified.
    2. BASELINE     : after conditioning the operator places a healthy potato
       and sends BASELINE_START on the Serial Monitor. For
       after a 10-minute settling interval, BASELINE_DURATION_SEC of
       5-sample-median ADC values are collected and mean/sample standard
       deviation are computed (Welford). The settling interval is an
       engineering assumption, not a published MQ-135 requirement.
       tolerance = max(SIGMA_MULTIPLIER x std, TOLERANCE_FLOOR_ADC)
       The reference (mean, std, tolerance) is saved in NVS and NEVER updated
       automatically. Only RESET_BASELINE / FACTORY_RESET (+CONFIRM) erase it.
    3. DAILY        : monitoring days are fixed 24 h windows anchored at the
       first valid NTP time after the baseline finished. For each COMPLETE day
         daily_mean = mean of valid ADC samples in that day
         deviation  = daily_mean - reference_mean      (always vs. the FIXED
                                                         reference, never vs.
                                                         yesterday)
         deviated   = |deviation| > tolerance
       The ADC direction of spoilage is unknown, so deviation is two-sided.
    4. DECISION     : CONSECUTIVE_DAYS_REQUIRED consecutive deviated, complete
       days -> POSSIBLE QUALITY CHANGE (latched until the experiment is reset).
       An incomplete day (coverage < MIN_DAY_COVERAGE) is never counted as a
       24 h observation and breaks the consecutive chain.
    5. DHT22 temperature/humidity are logged as environmental context only.
       They never influence the monitoring state.

  TIMEKEEPING / POWER-LOSS STRATEGY
    - Day boundaries use NTP epoch time. ESP32 has no battery-backed clock.
    - Samples taken while time is not valid are NOT assigned to any day.
    - After a restart the in-progress day is restored from NVS (checkpoint
      every 15 min, so at most ~15 min of data is lost per interruption).
      Missing time lowers that day's coverage; below MIN_DAY_COVERAGE the day
      is INCOMPLETE.
    - After every boot (outside conditioning) the MQ-135 re-warms for
      POST_BOOT_WARMUP_SEC; those samples are excluded.
    - A reboot during conditioning resets its progress to zero; a reboot
      during baseline discards that partial baseline and requires manual restart.

  NOT COMPILED OR HARDWARE-TESTED BY THE AUTHOR OF THIS FILE ON REAL ESP32
  HARDWARE. Verify on your own board before relying on it.
  ============================================================================
*/

#include <WiFi.h>
#include <PubSubClient.h>
#include <DHT.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Preferences.h>
#include <time.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <stddef.h>
#include <ctype.h>
#include "esp_timer.h"

#define FIRMWARE_VERSION "fixed-ref-1.1"

// ============================================================================
// 1. WI-FI (fill in; do not publish this file with real credentials)
// ============================================================================
const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

// ============================================================================
// 2. MQTT (topics and IDs unchanged from the original firmware)
// ============================================================================
const char* MQTT_SERVER = "broker.hivemq.com";
const int   MQTT_PORT   = 1883;
const char* DEVICE_ID   = "ayush-7k3q-esp32";
const char* TELEMETRY_TOPIC = "foodmonitor/ayush-7k3q-esp32/telemetry";
const char* STATUS_TOPIC    = "foodmonitor/ayush-7k3q-esp32/status";

// ============================================================================
// 3. NTP
// ============================================================================
const char*    NTP_SERVER_PRIMARY   = "pool.ntp.org";
const char*    NTP_SERVER_SECONDARY = "time.google.com";
const uint32_t MIN_VALID_EPOCH      = 1735689600UL;  // 2025-01-01 UTC; earlier = not synced

// ============================================================================
// 4. PINS
// ============================================================================
#define DHT_PIN    4
#define DHT_TYPE   DHT22
#define MQ135_PIN  35   // ADC1_CH7, input-only, safe with Wi-Fi
// GPIO25 buzzer: the original firmware had no buzzer code, so none is added.
// The pin is deliberately NOT driven here (an active-low buzzer would sound).
#define BUZZER_PIN 25

// MQ-135 enabled by default. Requires a regulated 5 V supply for the module
// and a divider that keeps the ADC pin <= 3.3 V (see wiring checklist).
const bool MQ135_ENABLED = true;

// ============================================================================
// 5. OLED
// ============================================================================
#define SCREEN_WIDTH   128
#define SCREEN_HEIGHT  64
#define OLED_SDA       18
#define OLED_SCL       19
#define OLED_ADDRESS   0x3C
const uint32_t OLED_I2C_CLOCK_HZ = 100000;  // as original; 400000 is faster if wiring allows

// ============================================================================
// 6. EXPERIMENT PARAMETERS
//    These are copied into NVS when an experiment starts and then FROZEN.
//    To apply changed values: send FACTORY_RESET then CONFIRM.
// ============================================================================
const uint32_t CONDITIONING_DURATION_SEC = 24UL * 60UL * 60UL;  // 24 h
const uint32_t BASELINE_SETTLE_SEC       = 10UL * 60UL;         // 10 min handling/box settling (engineering assumption)
const uint32_t BASELINE_DURATION_SEC     = 30UL * 60UL;         // 30 min reference capture after settling
const uint32_t MONITORING_DAY_SEC        = 24UL * 60UL * 60UL;  // 24 h day window
// For a quick bench test of the whole flow (NOT experimental data) temporarily
// shorten conditioning, settling, baseline and day durations, then FACTORY_RESET.

const uint32_t POST_BOOT_WARMUP_SEC = 30UL * 60UL;  // assumption; capped by conditioning target
const bool     AUTO_START_BASELINE  = false;        // false = wait for operator BASELINE_START
const uint32_t BASELINE_MIN_SAMPLES = 324; // >=90% of 360 expected samples in a 30 min / 5 s baseline

const float    SIGMA_MULTIPLIER         = 3.0f;   // proposed engineering rule
const float    TOLERANCE_FLOOR_ADC      = 1.0f;   // numerical guard (std == 0), not a spoilage threshold
const uint32_t CONSECUTIVE_DAYS_REQUIRED = 2;     // proposed engineering rule
const float    MIN_DAY_COVERAGE         = 0.90f;  // a day needs >= 90 % valid-sample time (assumption)
const bool     LATCH_QUALITY_CHANGE     = true;   // keep alert until reset

// ============================================================================
// 7. SAMPLING AND VALIDITY GUARDS
// ============================================================================
const uint32_t SAMPLE_INTERVAL_MS  = 5000;   // acquisition + telemetry period
const uint32_t SAMPLE_INTERVAL_SEC = 5;
const uint32_t MQ_BURST_SPACING_MS = 20;     // spacing of the 5 ADC reads (non-blocking)
const int      MQ135_SAMPLES       = 5;      // median filter size
const uint32_t MAX_CREDIT_SEC      = 30;     // max time credited to one sample (network stalls)
const uint32_t CHECKPOINT_INTERVAL_MS = 15UL * 60UL * 1000UL;

// Wiring-fault guards for the raw ADC (not spoilage thresholds):
const int     MQ135_ADC_MIN_VALID   = 20;    // ~0 V : module unpowered / AO open / shorted
const int     MQ135_ADC_MAX_VALID   = 4085;  // saturated : divider missing/wrong
const int     MQ135_MAX_CENTRAL_SPREAD = 200; // PROVISIONAL wiring/noise guard; validate on bench, not a spoilage threshold
const uint8_t SENSOR_ERROR_AFTER_INVALID = 6; // consecutive invalid cycles (~30 s)

// ============================================================================
// 8. NETWORK TIMING
// ============================================================================
const uint32_t WIFI_RETRY_INTERVAL_MS = 15000;
const uint32_t MQTT_RETRY_MIN_MS      = 5000;
const uint32_t MQTT_RETRY_MAX_MS      = 60000;  // backoff limits blocking connect attempts

// ============================================================================
// 9. TYPES
// ============================================================================
enum ExperimentPhase { PHASE_CONDITIONING = 0, PHASE_BASELINE = 1, PHASE_MONITORING = 2 };
enum DayResult { DAY_NONE = 0, DAY_WITHIN = 1, DAY_DEVIATED = 2, DAY_INCOMPLETE = 3 };
enum MonitoringState {
  STATE_SENSOR_WARMING = 0,
  STATE_WAITING_BASELINE_START,
  STATE_BASELINE_COLLECTION,
  STATE_STABLE,
  STATE_OBSERVING,
  STATE_POSSIBLE_QUALITY_CHANGE,
  STATE_SENSOR_ERROR
};
enum PendingAction { PENDING_NONE = 0, PENDING_RESET_BASELINE, PENDING_FACTORY_RESET };

// All fields are 4 bytes -> no padding -> checksum is deterministic.
struct PersistState {
  uint32_t magic;
  uint32_t version;
  uint32_t phase;
  uint32_t qualityLatched;
  uint32_t conditioningTargetSec;   // frozen experiment parameters
  uint32_t baselineTargetSec;
  uint32_t daySec;
  uint32_t conditioningDoneSec;     // cumulative powered, valid-reading seconds
  float    refMean;                 // fixed healthy-potato reference (ADC counts)
  float    refStd;
  float    refTolerance;
  uint32_t refSampleCount;
  uint32_t anchorEpoch;             // start of monitoring day 0 (0 = not yet set)
  int32_t  lastEvaluatedDay;
  uint32_t consecutiveDeviation;
  uint32_t lastDayResult;
  float    lastDailyMean;
  float    lastDailyDeviation;
  float    lastDailyCoverage;
  int32_t  accDayIndex;             // day currently accumulating (-1 none)
  uint32_t accCreditSec;
  uint32_t accCount;
  uint32_t accSum;                  // sum of integer ADC medians (exact)
  uint32_t accTCount;
  int32_t  accTSumTenths;
  uint32_t accHCount;
  uint32_t accHSumTenths;
  uint32_t checksum;
};

struct DayRecord {
  int32_t  dayIndex;
  uint32_t result;
  float    mean;
  float    deviation;
  float    coverage;
  float    meanTempC;
  float    meanHumidity;
};

const int HISTORY_SIZE = 30;
struct HistoryBlob {
  uint32_t  magic;
  uint32_t  count;
  DayRecord rec[HISTORY_SIZE];
  uint32_t  checksum;
};

struct BaselineRun {
  bool     active;
  uint32_t n;
  double   mean;
  double   m2;
  uint32_t settleSec;
  uint32_t creditSec;
};

struct JsonWriter {
  char*  buf;
  size_t cap;
  size_t len;
  bool   overflow;
  bool   first;
};

const uint32_t STATE_MAGIC   = 0x46524546UL;  // 'FREF'
const uint32_t STATE_VERSION = 1;
const uint32_t HIST_MAGIC    = 0x48495354UL;  // 'HIST'
const char* NVS_NAMESPACE = "foodmon";
const char* NVS_KEY_STATE = "state";
const char* NVS_KEY_HIST  = "hist";

// ============================================================================
// 10. GLOBAL OBJECTS AND RUNTIME STATE
// ============================================================================
DHT dht(DHT_PIN, DHT_TYPE);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
WiFiClient espClient;
PubSubClient mqttClient(espClient);
Preferences prefs;

PersistState ps;
HistoryBlob  hist;
BaselineRun  baselineRun;

bool oledReady = false;
bool nvsOk = true;
bool psDirty = false;
bool timeWasValid = false;
bool wifiWasUp = false;
bool wifiBeginIssued = false;

uint32_t lastWiFiAttemptMs = 0;
uint32_t lastMqttAttemptMs = 0;
uint32_t mqttRetryDelayMs = MQTT_RETRY_MIN_MS;
uint32_t lastCheckpointMs = 0;
uint32_t lastBurstStartMs = 0;
uint32_t lastBurstSampleMs = 0;
uint32_t lastCycleUptimeSec = 0;
bool     haveLastCycle = false;

// DHT22 (environmental context only)
float temperatureRaw = NAN, humidityRaw = NAN;
float temperatureFiltered = NAN, humidityFiltered = NAN;
bool  temperatureValid = false, humidityValid = false;
const int FILTER_WINDOW = 5;
float temperatureBuffer[FILTER_WINDOW];
float humidityBuffer[FILTER_WINDOW];
int   filterIndex = 0, filterCount = 0;

// Original short environmental baseline (kept; context only, RAM only)
const int BASELINE_SAMPLES = 30;
float temperatureBaselineSum = 0, humidityBaselineSum = 0;
float temperatureBaseline = NAN, humidityBaseline = NAN;
int   baselineCount = 0;
bool  baselineReady = false;   // ORIGINAL meaning: temperature/humidity baseline ready

// MQ-135
int  mq135Filtered = -1;       // validated 5-sample median, -1 when invalid
int  mq135LastMedian = -1;     // last median even if rejected (diagnostics)
bool mq135SampleValid = false;
uint8_t mq135InvalidStreak = 0;
bool mq135SensorFault = false;
int  mq135Burst[MQ135_SAMPLES];
int  mq135BurstIndex = 0;
bool mq135BurstActive = false;

// Serial commands
char cmdBuf[32];
uint8_t cmdLen = 0;
PendingAction pendingAction = PENDING_NONE;
uint32_t pendingDeadlineMs = 0;

char stateDetail[40];   // OLED shows only the first 21 characters
char jsonPayload[1280];

// ============================================================================
// 11. SMALL HELPERS
// ============================================================================
uint32_t uptimeSec() { return (uint32_t)(esp_timer_get_time() / 1000000LL); }

bool timeIsValid() { return (uint32_t)time(nullptr) >= MIN_VALID_EPOCH; }
uint32_t epochNow() { return (uint32_t)time(nullptr); }

uint32_t minU32(uint32_t a, uint32_t b) { return a < b ? a : b; }

uint32_t fnv1a(const void* data, size_t len) {
  const uint8_t* p = (const uint8_t*)data;
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < len; i++) { h ^= p[i]; h *= 16777619UL; }
  return h;
}

const char* stateName(MonitoringState s) {
  switch (s) {
    case STATE_SENSOR_WARMING:          return "SENSOR WARMING";
    case STATE_WAITING_BASELINE_START:  return "WAITING FOR BASELINE START";
    case STATE_BASELINE_COLLECTION:     return "BASELINE COLLECTION";
    case STATE_STABLE:                  return "STABLE";
    case STATE_OBSERVING:               return "OBSERVING";
    case STATE_POSSIBLE_QUALITY_CHANGE: return "POSSIBLE QUALITY CHANGE";
    default:                            return "SENSOR ERROR";
  }
}

const char* stateNameShort(MonitoringState s) {  // fits 128 px at text size 1
  return (s == STATE_POSSIBLE_QUALITY_CHANGE) ? "POSS. QUALITY CHANGE" : stateName(s);
}

const char* dayResultName(uint32_t r) {
  switch (r) {
    case DAY_WITHIN:     return "WITHIN";
    case DAY_DEVIATED:   return "DEVIATED";
    case DAY_INCOMPLETE: return "INCOMPLETE";
    default:             return "NONE";
  }
}

// Post-boot MQ-135 re-warm (never longer than the conditioning target).
uint32_t postBootWarmupSec() { return minU32(POST_BOOT_WARMUP_SEC, ps.conditioningTargetSec); }
bool isPostBootWarmup() {
  return ps.phase != PHASE_CONDITIONING && uptimeSec() < postBootWarmupSec();
}

bool qualityChangeFlag() {
  if (ps.phase != PHASE_MONITORING) return false;
  if (LATCH_QUALITY_CHANGE) return ps.qualityLatched != 0;
  return ps.consecutiveDeviation >= CONSECUTIVE_DAYS_REQUIRED;
}

// ============================================================================
// 12. PERSISTENT STORAGE (NVS)
// ============================================================================
uint32_t stateChecksum(const PersistState& s) { return fnv1a(&s, offsetof(PersistState, checksum)); }
uint32_t historyChecksum(const HistoryBlob& h) { return fnv1a(&h, offsetof(HistoryBlob, checksum)); }

void resetDayAccumulators() {
  ps.accCreditSec = 0; ps.accCount = 0; ps.accSum = 0;
  ps.accTCount = 0; ps.accTSumTenths = 0; ps.accHCount = 0; ps.accHSumTenths = 0;
}

// keepConditioning = true keeps the already-accumulated conditioning time.
void initFreshState(bool keepConditioning) {
  uint32_t keptConditioning = keepConditioning ? ps.conditioningDoneSec : 0;
  memset(&ps, 0, sizeof(ps));
  ps.magic = STATE_MAGIC;
  ps.version = STATE_VERSION;
  ps.conditioningTargetSec = CONDITIONING_DURATION_SEC;
  ps.baselineTargetSec = BASELINE_DURATION_SEC;
  ps.daySec = MONITORING_DAY_SEC;
  ps.conditioningDoneSec = keptConditioning;
  ps.phase = (keptConditioning >= ps.conditioningTargetSec) ? PHASE_BASELINE : PHASE_CONDITIONING;
  ps.lastEvaluatedDay = -1;
  ps.accDayIndex = -1;
  ps.lastDayResult = DAY_NONE;
  ps.lastDailyMean = NAN;
  ps.lastDailyDeviation = NAN;
  ps.lastDailyCoverage = NAN;
  memset(&baselineRun, 0, sizeof(baselineRun));
}

bool stateLooksSane(const PersistState& s) {
  if (s.magic != STATE_MAGIC || s.version != STATE_VERSION) return false;
  if (s.checksum != stateChecksum(s)) return false;
  if (s.phase > PHASE_MONITORING) return false;
  if (s.daySec == 0 || s.conditioningTargetSec == 0 || s.baselineTargetSec == 0) return false;
  if (s.conditioningDoneSec > s.conditioningTargetSec) return false;
  if (s.accCreditSec > s.daySec || s.accCount > (s.daySec / SAMPLE_INTERVAL_SEC + 10UL)) return false;
  if (s.lastEvaluatedDay < -1 || s.accDayIndex < -1) return false;
  if (s.lastDayResult > DAY_INCOMPLETE) return false;
  if (s.phase == PHASE_MONITORING) {
    if (!isfinite(s.refMean) || !isfinite(s.refTolerance) || s.refTolerance <= 0.0f) return false;
  }
  return true;
}

void saveStateNow() {
  ps.checksum = stateChecksum(ps);
  size_t written = prefs.putBytes(NVS_KEY_STATE, &ps, sizeof(ps));
  nvsOk = (written == sizeof(ps));
  if (!nvsOk) Serial.println("NVS: state write FAILED");
  psDirty = false;
  lastCheckpointMs = millis();
}

void saveHistory() {
  hist.checksum = historyChecksum(hist);
  size_t written = prefs.putBytes(NVS_KEY_HIST, &hist, sizeof(hist));
  if (written != sizeof(hist)) { nvsOk = false; Serial.println("NVS: history write FAILED"); }
}

void appendHistory(const DayRecord& r) {
  if (hist.count >= (uint32_t)HISTORY_SIZE) {
    memmove(&hist.rec[0], &hist.rec[1], (HISTORY_SIZE - 1) * sizeof(DayRecord));
    hist.count = HISTORY_SIZE - 1;
  }
  hist.rec[hist.count++] = r;
}

void loadPersistentState() {
  bool ok = false;
  if (prefs.getBytesLength(NVS_KEY_STATE) == sizeof(PersistState)) {
    PersistState tmp;
    prefs.getBytes(NVS_KEY_STATE, &tmp, sizeof(tmp));
    if (stateLooksSane(tmp)) { ps = tmp; ok = true; }
  }
  if (!ok) {
    if (prefs.getBytesLength(NVS_KEY_STATE) > 0) {
      Serial.println("NVS: stored state invalid/incompatible -> starting a NEW experiment");
    } else {
      Serial.println("NVS: no stored state -> starting a NEW experiment");
    }
    initFreshState(false);
    saveStateNow();
  }

  ok = false;
  if (prefs.getBytesLength(NVS_KEY_HIST) == sizeof(HistoryBlob)) {
    HistoryBlob tmp;
    prefs.getBytes(NVS_KEY_HIST, &tmp, sizeof(tmp));
    if (tmp.magic == HIST_MAGIC && tmp.count <= (uint32_t)HISTORY_SIZE &&
        tmp.checksum == historyChecksum(tmp)) { hist = tmp; ok = true; }
  }
  if (!ok) {
    memset(&hist, 0, sizeof(hist));
    hist.magic = HIST_MAGIC;
  }
  memset(&baselineRun, 0, sizeof(baselineRun));   // baseline collection is never resumed

  // Conservative safety policy: if the ESP32 restarted during the 24 h
  // conditioning phase, restart the full conditioning interval. The firmware
  // cannot prove that the MQ-135 heater remained powered while the ESP32 was
  // off. This avoids crediting an unknown power-off interval.
  if (ps.phase == PHASE_CONDITIONING && ps.conditioningDoneSec > 0) {
    ps.conditioningDoneSec = 0;
    psDirty = true;
    saveStateNow();
    Serial.println("Conditioning interrupted by reboot: restarting the full 24 h interval.");
  }
}

void resetExperiment(bool keepConditioning) {
  initFreshState(keepConditioning);
  memset(&hist, 0, sizeof(hist));
  hist.magic = HIST_MAGIC;
  saveStateNow();
  saveHistory();
  Serial.println(keepConditioning ? "Experiment reset (conditioning kept)." : "Factory reset done.");
}

// ============================================================================
// 13. TIME SERVICE
// ============================================================================
void serviceTimeStatus() {
  bool valid = timeIsValid();
  if (valid && !timeWasValid) {
    Serial.printf("NTP time valid. Epoch=%lu\n", (unsigned long)epochNow());
  } else if (!valid && timeWasValid) {
    Serial.println("Time no longer valid (unexpected).");
  }
  timeWasValid = valid;
}

// ============================================================================
// 14. OLED
// ============================================================================
void initializeOLED() {
  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(OLED_I2C_CLOCK_HZ);
  Serial.println("Initializing OLED...");
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    Serial.println("OLED initialization failed!");
    oledReady = false;
    return;
  }
  oledReady = true;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 10);
  display.println("FOOD MONITOR");
  display.setCursor(0, 25);
  display.println("System starting...");
  display.display();
  Serial.println("OLED initialized!");
}

void updateOLED(MonitoringState state) {
  if (!oledReady) return;
  char line[28];

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  display.setCursor(0, 0);
  display.print("FOOD MONITOR");
  if (timeIsValid()) { display.setCursor(104, 0); display.print("NTP"); }
  display.drawLine(0, 9, 127, 9, SSD1306_WHITE);

  display.setCursor(0, 12);
  if (temperatureValid && humidityValid) {
    snprintf(line, sizeof(line), "T:%.1fC H:%.1f%%", (double)temperatureFiltered, (double)humidityFiltered);
  } else {
    snprintf(line, sizeof(line), "T:%s H:%s", temperatureValid ? "ok" : "ERR", humidityValid ? "ok" : "ERR");
  }
  display.print(line);

  display.setCursor(0, 22);
  if (!MQ135_ENABLED)        snprintf(line, sizeof(line), "MQ135: OFF");
  else if (mq135SampleValid) snprintf(line, sizeof(line), "MQ135: %d adc", mq135Filtered);
  else                       snprintf(line, sizeof(line), "MQ135: INVALID");
  display.print(line);

  display.setCursor(0, 32);
  snprintf(line, sizeof(line), "WiFi:%s MQTT:%s",
           WiFi.status() == WL_CONNECTED ? "OK" : "--",
           mqttClient.connected() ? "OK" : "--");
  display.print(line);

  display.setCursor(0, 44);
  display.print(stateNameShort(state));

  display.setCursor(0, 55);
  snprintf(line, sizeof(line), "%.21s", stateDetail);   // 21 chars max per OLED line
  display.print(line);

  display.display();
}

// ============================================================================
// 15. WI-FI / MQTT (non-blocking Wi-Fi; MQTT with back-off)
// ============================================================================
void serviceWiFi(uint32_t nowMs) {
  if (WiFi.status() == WL_CONNECTED) {
    if (!wifiWasUp) {
      wifiWasUp = true;
      Serial.print("WiFi connected. IP: ");
      Serial.println(WiFi.localIP());
    }
    return;
  }
  if (wifiWasUp) { wifiWasUp = false; Serial.println("WiFi lost."); }
  if (!wifiBeginIssued || (nowMs - lastWiFiAttemptMs >= WIFI_RETRY_INTERVAL_MS)) {
    lastWiFiAttemptMs = nowMs;
    wifiBeginIssued = true;
    Serial.println("Connecting to WiFi...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

bool connectMQTT() {
  Serial.print("Connecting to MQTT...");
  bool connected = mqttClient.connect(DEVICE_ID, STATUS_TOPIC, 0, true, "offline");
  if (connected) {
    Serial.println("connected!");
    mqttClient.publish(STATUS_TOPIC, "online", true);
  } else {
    Serial.print("failed, state=");
    Serial.println(mqttClient.state());
  }
  return connected;
}

void serviceMQTT(uint32_t nowMs) {
  if (WiFi.status() != WL_CONNECTED) return;
  if (mqttClient.connected()) {
    mqttClient.loop();
    mqttRetryDelayMs = MQTT_RETRY_MIN_MS;
    return;
  }
  if (nowMs - lastMqttAttemptMs >= mqttRetryDelayMs) {
    lastMqttAttemptMs = nowMs;
    if (connectMQTT()) {
      mqttRetryDelayMs = MQTT_RETRY_MIN_MS;
    } else {
      mqttRetryDelayMs = minU32(mqttRetryDelayMs * 2, MQTT_RETRY_MAX_MS);
    }
  }
}

// ============================================================================
// 16. DHT22 (environmental context only)
// ============================================================================
float calculateAverage(float buffer[], int count) {
  if (count <= 0) return NAN;
  float sum = 0;
  for (int i = 0; i < count; i++) sum += buffer[i];
  return sum / count;
}

void updateTemperatureHumidityFilter() {
  temperatureBuffer[filterIndex] = temperatureRaw;
  humidityBuffer[filterIndex] = humidityRaw;
  filterIndex++;
  if (filterIndex >= FILTER_WINDOW) filterIndex = 0;
  if (filterCount < FILTER_WINDOW) filterCount++;
  temperatureFiltered = calculateAverage(temperatureBuffer, filterCount);
  humidityFiltered = calculateAverage(humidityBuffer, filterCount);
}

// Original short T/H baseline kept for dashboard compatibility. Context only.
void updateEnvironmentBaseline() {
  if (baselineReady) return;
  temperatureBaselineSum += temperatureFiltered;
  humidityBaselineSum += humidityFiltered;
  baselineCount++;
  if (baselineCount >= BASELINE_SAMPLES) {
    temperatureBaseline = temperatureBaselineSum / BASELINE_SAMPLES;
    humidityBaseline = humidityBaselineSum / BASELINE_SAMPLES;
    baselineReady = true;
    Serial.printf("Environmental (T/H) baseline ready: %.2f C, %.2f %%\n",
                  (double)temperatureBaseline, (double)humidityBaseline);
  }
}

void readDHT22() {
  temperatureRaw = dht.readTemperature();
  humidityRaw = dht.readHumidity();
  temperatureValid = !isnan(temperatureRaw) && temperatureRaw >= -40.0f && temperatureRaw <= 80.0f;
  humidityValid = !isnan(humidityRaw) && humidityRaw >= 0.0f && humidityRaw <= 100.0f;
  if (temperatureValid && humidityValid) {
    updateTemperatureHumidityFilter();
    updateEnvironmentBaseline();
  } else {
    // Do not blend pre-fault samples into the first readings after recovery.
    filterIndex = 0;
    filterCount = 0;
    temperatureFiltered = NAN;
    humidityFiltered = NAN;
    Serial.println("DHT22 validation failed (context data only); filter history cleared.");
  }
}

// ============================================================================
// 17. MQ-135 ACQUISITION (non-blocking burst + median + validity)
// ============================================================================
// Reads one ADC value every MQ_BURST_SPACING_MS without delay(); returns true
// when a complete 5-sample burst is ready in mq135Burst[].
bool serviceMQ135Burst(uint32_t nowMs) {
  if (!mq135BurstActive) {
    if (nowMs - lastBurstStartMs < SAMPLE_INTERVAL_MS) return false;
    mq135BurstActive = true;
    mq135BurstIndex = 0;
    lastBurstStartMs = nowMs;
    lastBurstSampleMs = nowMs - MQ_BURST_SPACING_MS;
  }
  if (nowMs - lastBurstSampleMs >= MQ_BURST_SPACING_MS) {
    lastBurstSampleMs = nowMs;
    mq135Burst[mq135BurstIndex++] = analogRead(MQ135_PIN);
    if (mq135BurstIndex >= MQ135_SAMPLES) {
      mq135BurstActive = false;
      return true;
    }
  }
  return false;
}

void evaluateMQ135Burst() {
  int s[MQ135_SAMPLES];
  for (int i = 0; i < MQ135_SAMPLES; i++) s[i] = mq135Burst[i];
  for (int i = 1; i < MQ135_SAMPLES; i++) {          // insertion sort
    int key = s[i];
    int j = i - 1;
    while (j >= 0 && s[j] > key) { s[j + 1] = s[j]; j--; }
    s[j + 1] = key;
  }
  int median = s[MQ135_SAMPLES / 2];
  int centralSpread = s[MQ135_SAMPLES - 2] - s[1];
  mq135LastMedian = median;

  bool valid = (median >= MQ135_ADC_MIN_VALID) && (median <= MQ135_ADC_MAX_VALID) &&
               (centralSpread <= MQ135_MAX_CENTRAL_SPREAD);
  mq135SampleValid = valid;
  mq135Filtered = valid ? median : -1;

  if (valid) {
    mq135InvalidStreak = 0;
    if (mq135SensorFault) { mq135SensorFault = false; Serial.println("MQ135: reading valid again."); }
  } else {
    if (mq135InvalidStreak < 255) mq135InvalidStreak++;
    if (mq135InvalidStreak >= SENSOR_ERROR_AFTER_INVALID && !mq135SensorFault) {
      mq135SensorFault = true;
      Serial.println("MQ135: SENSOR ERROR (invalid readings).");
    }
  }
}

void markMQ135Unavailable() {
  mq135SampleValid = false;
  mq135Filtered = -1;
  mq135LastMedian = -1;
}

// ============================================================================
// 18. BASELINE COLLECTION (fixed healthy-potato reference)
// ============================================================================
void startBaselineCollection() {
  memset(&baselineRun, 0, sizeof(baselineRun));
  baselineRun.active = true;
  Serial.printf("BASELINE collection started (%lu s). Healthy potato must be in place.\n",
                (unsigned long)ps.baselineTargetSec);
}

// Returns nullptr on success, otherwise the reason it cannot start.
const char* tryStartBaseline() {
  if (ps.phase == PHASE_CONDITIONING) return "conditioning not finished";
  if (ps.phase == PHASE_MONITORING)   return "reference already stored (use RESET_BASELINE for a new experiment)";
  if (baselineRun.active)             return "baseline collection already running";
  if (!MQ135_ENABLED || mq135SensorFault || !mq135SampleValid) return "MQ135 reading not valid";
  if (isPostBootWarmup())             return "post-boot warm-up still running";
  startBaselineCollection();
  return nullptr;
}

void addBaselineSample(int value) {  // Welford running mean / variance
  baselineRun.n++;
  double delta = (double)value - baselineRun.mean;
  baselineRun.mean += delta / (double)baselineRun.n;
  baselineRun.m2 += delta * ((double)value - baselineRun.mean);
}

void finalizeBaseline() {
  double variance = (baselineRun.n > 1) ? baselineRun.m2 / (double)(baselineRun.n - 1) : 0.0;
  float stdDev = (float)sqrt(variance);
  float tolerance = SIGMA_MULTIPLIER * stdDev;
  if (tolerance < TOLERANCE_FLOOR_ADC) tolerance = TOLERANCE_FLOOR_ADC;

  ps.refMean = (float)baselineRun.mean;
  ps.refStd = stdDev;
  ps.refTolerance = tolerance;
  ps.refSampleCount = baselineRun.n;
  ps.phase = PHASE_MONITORING;
  ps.anchorEpoch = 0;
  ps.accDayIndex = -1;
  ps.lastEvaluatedDay = -1;
  ps.consecutiveDeviation = 0;
  ps.qualityLatched = 0;
  ps.lastDayResult = DAY_NONE;
  resetDayAccumulators();
  baselineRun.active = false;
  saveStateNow();

  Serial.println();
  Serial.println("===== FIXED REFERENCE STORED (will NOT auto-update) =====");
  Serial.printf("Reference ADC mean : %.2f counts (uncalibrated)\n", (double)ps.refMean);
  Serial.printf("Baseline std dev   : %.2f counts\n", (double)ps.refStd);
  Serial.printf("Noise tolerance    : %.2f counts (%.1f x std, floor %.1f)\n",
                (double)ps.refTolerance, (double)SIGMA_MULTIPLIER, (double)TOLERANCE_FLOOR_ADC);
  Serial.printf("Samples            : %lu\n", (unsigned long)ps.refSampleCount);
  Serial.println("=========================================================");
}

// ============================================================================
// 19. DAILY MONITORING
// ============================================================================
void finalizeDay(int32_t dayIndex) {
  float coverage = (float)ps.accCreditSec / (float)ps.daySec;
  if (coverage > 1.0f) coverage = 1.0f;

  DayRecord rec;
  memset(&rec, 0, sizeof(rec));
  rec.dayIndex = dayIndex;
  rec.coverage = coverage;
  rec.mean = (ps.accCount > 0) ? (float)((double)ps.accSum / (double)ps.accCount) : NAN;
  rec.deviation = NAN;
  rec.meanTempC = (ps.accTCount > 0) ? (float)((double)ps.accTSumTenths / 10.0 / (double)ps.accTCount) : NAN;
  rec.meanHumidity = (ps.accHCount > 0) ? (float)((double)ps.accHSumTenths / 10.0 / (double)ps.accHCount) : NAN;

  bool complete = (ps.accCount > 0) && (coverage >= MIN_DAY_COVERAGE);
  if (complete) {
    float deviation = rec.mean - ps.refMean;          // vs FIXED reference
    rec.deviation = deviation;
    bool deviated = fabsf(deviation) > ps.refTolerance;
    if (deviated) {
      ps.consecutiveDeviation++;
      ps.lastDayResult = DAY_DEVIATED;
      if (ps.consecutiveDeviation >= CONSECUTIVE_DAYS_REQUIRED) ps.qualityLatched = 1;
    } else {
      ps.consecutiveDeviation = 0;
      ps.lastDayResult = DAY_WITHIN;
    }
    ps.lastDailyMean = rec.mean;
    ps.lastDailyDeviation = deviation;
  } else {
    // Partial day: not a valid 24 h observation. Breaks the consecutive chain.
    ps.consecutiveDeviation = 0;
    ps.lastDayResult = DAY_INCOMPLETE;
    ps.lastDailyMean = NAN;
    ps.lastDailyDeviation = NAN;
  }
  ps.lastDailyCoverage = coverage;
  ps.lastEvaluatedDay = dayIndex;
  rec.result = ps.lastDayResult;

  appendHistory(rec);
  saveHistory();

  Serial.printf("DAY %ld closed: %s, coverage %.1f %%, mean %.2f, deviation %.2f (tol %.2f), consecutive %lu\n",
                (long)dayIndex, dayResultName(rec.result), (double)(coverage * 100.0f),
                (double)rec.mean, (double)rec.deviation, (double)ps.refTolerance,
                (unsigned long)ps.consecutiveDeviation);
  if (qualityChangeFlag()) Serial.println("*** POSSIBLE QUALITY CHANGE (engineering rule, not a validated diagnosis) ***");
}

void serviceDailyRollover() {
  if (ps.phase != PHASE_MONITORING || !timeIsValid()) return;

  if (ps.anchorEpoch == 0) {                       // first valid time after baseline
    ps.anchorEpoch = epochNow();
    ps.accDayIndex = 0;
    resetDayAccumulators();
    saveStateNow();
    Serial.printf("Monitoring day 0 anchored at epoch %lu\n", (unsigned long)ps.anchorEpoch);
    return;
  }

  uint32_t now = epochNow();
  if (now < ps.anchorEpoch) return;                // clock anomaly: ignore
  int32_t current = (int32_t)((now - ps.anchorEpoch) / ps.daySec);

  if (ps.accDayIndex < 0) {                        // state restored without accumulator
    ps.accDayIndex = current;
    resetDayAccumulators();
    psDirty = true;
    return;
  }
  if (current <= ps.accDayIndex) return;           // same day (or clock stepped back)

  finalizeDay(ps.accDayIndex);

  int32_t skipped = current - ps.accDayIndex - 1;  // whole days with no data at all
  if (skipped > 0) {
    ps.consecutiveDeviation = 0;
    ps.lastDayResult = DAY_INCOMPLETE;
    ps.lastDailyMean = NAN;
    ps.lastDailyDeviation = NAN;
    ps.lastDailyCoverage = 0.0f;
    int32_t keep = (skipped > HISTORY_SIZE) ? HISTORY_SIZE : skipped;
    for (int32_t i = skipped - keep; i < skipped; i++) {
      DayRecord rec;
      memset(&rec, 0, sizeof(rec));
      rec.dayIndex = ps.accDayIndex + 1 + i;
      rec.result = DAY_INCOMPLETE;
      rec.mean = NAN; rec.deviation = NAN; rec.coverage = 0.0f;
      rec.meanTempC = NAN; rec.meanHumidity = NAN;
      appendHistory(rec);
    }
    saveHistory();
    ps.lastEvaluatedDay = current - 1;
    Serial.printf("%ld whole day(s) without data marked INCOMPLETE.\n", (long)skipped);
  }
  ps.accDayIndex = current;
  resetDayAccumulators();
  saveStateNow();
}

// ============================================================================
// 20. EXPERIMENT ADVANCE (runs once per measurement cycle)
// ============================================================================
void advanceExperiment() {
  uint32_t upNow = uptimeSec();
  uint32_t dt = haveLastCycle ? (upNow - lastCycleUptimeSec) : SAMPLE_INTERVAL_SEC;
  haveLastCycle = true;
  lastCycleUptimeSec = upNow;
  if (dt > MAX_CREDIT_SEC) dt = MAX_CREDIT_SEC;   // long stalls/outages are not credited

  if (ps.phase == PHASE_CONDITIONING) {
    if (mq135SampleValid) {
      ps.conditioningDoneSec += dt;
      psDirty = true;
    }
    if (ps.conditioningDoneSec >= ps.conditioningTargetSec) {
      ps.phase = PHASE_BASELINE;
      saveStateNow();
      Serial.println("CONDITIONING complete. Place a healthy potato, then send BASELINE_START.");
      if (AUTO_START_BASELINE && mq135SampleValid) startBaselineCollection();
    }
    return;
  }

  if (ps.phase == PHASE_BASELINE) {
    if (baselineRun.active) {
      if (mq135SensorFault || isPostBootWarmup()) {
        baselineRun.active = false;
        Serial.println("Baseline collection ABORTED (sensor fault). Send BASELINE_START again.");
      } else if (mq135SampleValid) {
        if (baselineRun.settleSec < BASELINE_SETTLE_SEC) {
          baselineRun.settleSec += dt;
          if (baselineRun.settleSec >= BASELINE_SETTLE_SEC) {
            Serial.println("Baseline settling complete. Starting 30-minute reference capture.");
          }
        } else {
          addBaselineSample(mq135Filtered);
          baselineRun.creditSec += dt;
          if (baselineRun.creditSec >= ps.baselineTargetSec && baselineRun.n >= BASELINE_MIN_SAMPLES) {
            finalizeBaseline();
          }
        }
      }
    }
    return;
  }

  // PHASE_MONITORING
  serviceDailyRollover();
  if (ps.anchorEpoch == 0 || ps.accDayIndex < 0 || !timeIsValid()) return;  // unsynced samples not assigned to a day
  uint32_t now = epochNow();
  if (now < ps.anchorEpoch) return;
  if ((int32_t)((now - ps.anchorEpoch) / ps.daySec) != ps.accDayIndex) return;

  // Environmental context (never used for the decision)
  if (temperatureValid) { ps.accTCount++; ps.accTSumTenths += (int32_t)lroundf(temperatureRaw * 10.0f); psDirty = true; }
  if (humidityValid)    { ps.accHCount++; ps.accHSumTenths += (uint32_t)lroundf(humidityRaw * 10.0f); psDirty = true; }

  if (mq135SampleValid && !isPostBootWarmup()) {
    ps.accSum += (uint32_t)mq135Filtered;
    ps.accCount++;
    ps.accCreditSec += dt;
    psDirty = true;
  }
}

// ============================================================================
// 21. MONITORING STATE
// ============================================================================
MonitoringState computeMonitoringState() {
  if (!MQ135_ENABLED || mq135SensorFault)            return STATE_SENSOR_ERROR;
  if (qualityChangeFlag())                           return STATE_POSSIBLE_QUALITY_CHANGE;
  if (ps.phase == PHASE_CONDITIONING)                return STATE_SENSOR_WARMING;
  if (isPostBootWarmup())                            return STATE_SENSOR_WARMING;
  if (ps.phase == PHASE_BASELINE) {
    return baselineRun.active ? STATE_BASELINE_COLLECTION : STATE_WAITING_BASELINE_START;
  }
  if (ps.lastDayResult == DAY_WITHIN)                return STATE_STABLE;
  return STATE_OBSERVING;    // no full day yet, one deviation pending, or last day incomplete
}

// Detail text <= 21 characters so it fits the OLED line.
void buildStateDetail(MonitoringState st) {
  size_t n = sizeof(stateDetail);
  if (!MQ135_ENABLED) { snprintf(stateDetail, n, "MQ135 DISABLED"); return; }
  if (mq135SensorFault) { snprintf(stateDetail, n, "ADC INVALID"); return; }
  if (st == STATE_POSSIBLE_QUALITY_CHANGE) {
    snprintf(stateDetail, n, "ALERT LATCHED"); return;
  }
  if (ps.phase == PHASE_CONDITIONING) {
    snprintf(stateDetail, n, "COND %.1f/%.1f h",
             (double)ps.conditioningDoneSec / 3600.0, (double)ps.conditioningTargetSec / 3600.0);
    return;
  }
  if (isPostBootWarmup()) {
    uint32_t left = postBootWarmupSec() - uptimeSec();
    snprintf(stateDetail, n, "REWARM %lu MIN LEFT", (unsigned long)((left + 59) / 60));
    return;
  }
  if (st == STATE_WAITING_BASELINE_START) {
    snprintf(stateDetail, n, "SEND BASELINE_START");
    return;
  }
  if (st == STATE_BASELINE_COLLECTION) {
    if (baselineRun.settleSec < BASELINE_SETTLE_SEC) {
      uint32_t left = BASELINE_SETTLE_SEC - baselineRun.settleSec;
      snprintf(stateDetail, n, "SETTLE %lu MIN LEFT", (unsigned long)((left + 59) / 60));
    } else {
      snprintf(stateDetail, n, "BASE %lu/%lum n=%lu",
               (unsigned long)(baselineRun.creditSec / 60), (unsigned long)(ps.baselineTargetSec / 60),
               (unsigned long)baselineRun.n);
    }
    return;
  }
  if (!timeIsValid())          { snprintf(stateDetail, n, "NO TIME SYNC"); return; }
  if (ps.anchorEpoch == 0)     { snprintf(stateDetail, n, "ANCHORING TIME"); return; }
  switch (ps.lastDayResult) {
    case DAY_WITHIN:     snprintf(stateDetail, n, "LAST DAY WITHIN TOL"); break;
    case DAY_DEVIATED:   snprintf(stateDetail, n, "DEV DAYS %lu/%lu",
                                  (unsigned long)ps.consecutiveDeviation,
                                  (unsigned long)CONSECUTIVE_DAYS_REQUIRED); break;
    case DAY_INCOMPLETE: snprintf(stateDetail, n, "LAST DAY INCOMPLETE"); break;
    default:             snprintf(stateDetail, n, "WAIT 1ST FULL DAY"); break;
  }
}

// ============================================================================
// 22. TELEMETRY (original fields preserved + new fields)
// ============================================================================
void jwPrintf(JsonWriter& w, const char* fmt, ...) {
  if (w.overflow) return;
  va_list args;
  va_start(args, fmt);
  int written = vsnprintf(w.buf + w.len, w.cap - w.len, fmt, args);
  va_end(args);
  if (written < 0 || (size_t)written >= (w.cap - w.len)) { w.overflow = true; return; }
  w.len += (size_t)written;
}
void jwKey(JsonWriter& w, const char* key) { jwPrintf(w, "%s\"%s\":", w.first ? "" : ",", key); w.first = false; }
void jwString(JsonWriter& w, const char* key, const char* v) { jwKey(w, key); jwPrintf(w, "\"%s\"", v); }
void jwBool(JsonWriter& w, const char* key, bool v) { jwKey(w, key); jwPrintf(w, "%s", v ? "true" : "false"); }
void jwInt(JsonWriter& w, const char* key, long v) { jwKey(w, key); jwPrintf(w, "%ld", v); }
void jwIntOrNull(JsonWriter& w, const char* key, long v, bool valid) {
  jwKey(w, key);
  if (valid) jwPrintf(w, "%ld", v); else jwPrintf(w, "null");
}
void jwFloat(JsonWriter& w, const char* key, float v, int decimals) {
  jwKey(w, key);
  if (isnan(v) || isinf(v)) jwPrintf(w, "null"); else jwPrintf(w, "%.*f", decimals, (double)v);
}

void publishTelemetry(MonitoringState state) {
  if (!mqttClient.connected()) {
    Serial.println("MQTT unavailable. Publish skipped (daily data is kept in NVS).");
    return;
  }

  bool refReady = (ps.phase == PHASE_MONITORING);
  bool synced = timeIsValid();
  bool mqAvailable = MQ135_ENABLED && mq135SampleValid;
  float dayCoverage = (ps.accDayIndex >= 0) ? 100.0f * (float)ps.accCreditSec / (float)ps.daySec : NAN;
  float dayMeanSoFar = (ps.accCount > 0) ? (float)((double)ps.accSum / (double)ps.accCount) : NAN;
  float sinceRefDev = (refReady && mq135SampleValid) ? ((float)mq135Filtered - ps.refMean) : NAN;

  JsonWriter w = { jsonPayload, sizeof(jsonPayload), 0, false, true };
  jwPrintf(w, "{");

  // ---- ORIGINAL FIELDS (dashboard compatible, same meaning) ----
  jwString(w, "device_id", DEVICE_ID);
  jwFloat(w, "temperature", temperatureValid ? temperatureFiltered : NAN, 2);
  jwFloat(w, "humidity", humidityValid ? humidityFiltered : NAN, 2);
  jwIntOrNull(w, "mq135_raw", mq135Filtered, mq135SampleValid && MQ135_ENABLED);
  jwInt(w, "rssi", (long)WiFi.RSSI());
  jwString(w, "status", "online");
  jwFloat(w, "temperature_raw", temperatureValid ? temperatureRaw : NAN, 2);
  jwFloat(w, "humidity_raw", humidityValid ? humidityRaw : NAN, 2);
  jwFloat(w, "temperature_baseline", baselineReady ? temperatureBaseline : NAN, 2);
  jwFloat(w, "humidity_baseline", baselineReady ? humidityBaseline : NAN, 2);
  jwFloat(w, "temperature_deviation", (baselineReady && temperatureValid) ? temperatureFiltered - temperatureBaseline : NAN, 2);
  jwFloat(w, "humidity_deviation", (baselineReady && humidityValid) ? humidityFiltered - humidityBaseline : NAN, 2);
  jwBool(w, "baseline_ready", baselineReady);        // original meaning: T/H baseline
  jwBool(w, "mq135_available", mqAvailable);

  // ---- NEW FIELDS ----
  jwString(w, "fw", FIRMWARE_VERSION);
  jwInt(w, "uptime_s", (long)uptimeSec());
  jwBool(w, "time_synced", synced);
  jwString(w, "monitoring_state", stateName(state));
  jwString(w, "state_detail", stateDetail);
  jwBool(w, "possible_quality_change", qualityChangeFlag());
  jwString(w, "mq135_unit", "adc_counts_uncalibrated");
  jwIntOrNull(w, "mq135_last_median", mq135LastMedian, mq135LastMedian >= 0);
  jwBool(w, "mq135_ref_ready", refReady);
  jwFloat(w, "mq135_ref_mean", refReady ? ps.refMean : NAN, 2);
  jwFloat(w, "mq135_ref_std", refReady ? ps.refStd : NAN, 2);
  jwFloat(w, "mq135_ref_tolerance", refReady ? ps.refTolerance : NAN, 2);
  jwFloat(w, "mq135_dev_from_ref", sinceRefDev, 2);
  jwInt(w, "conditioning_done_s", (long)ps.conditioningDoneSec);
  jwInt(w, "conditioning_target_s", (long)ps.conditioningTargetSec);
  jwInt(w, "baseline_collected_s", (long)baselineRun.creditSec);
  jwInt(w, "baseline_target_s", (long)ps.baselineTargetSec);
  jwIntOrNull(w, "day_index", (long)ps.accDayIndex, refReady && ps.accDayIndex >= 0);
  jwFloat(w, "day_coverage_pct", dayCoverage, 1);
  jwFloat(w, "day_mean_so_far", dayMeanSoFar, 2);
  jwString(w, "last_day_result", dayResultName(ps.lastDayResult));
  jwFloat(w, "last_day_mean", ps.lastDailyMean, 2);
  jwFloat(w, "last_day_deviation", ps.lastDailyDeviation, 2);
  jwFloat(w, "last_day_coverage_pct", isnan(ps.lastDailyCoverage) ? NAN : ps.lastDailyCoverage * 100.0f, 1);
  jwInt(w, "consecutive_deviation_days", (long)ps.consecutiveDeviation);
  jwBool(w, "nvs_ok", nvsOk);

  // Dashboard compatibility aliases. Keep the canonical firmware fields above
  // as well, so older/newer dashboard builds can both consume this payload.
  jwString(w, "monitor_state", stateName(state));
  uint32_t remainingWarmup = 0;
  if (ps.phase == PHASE_CONDITIONING && ps.conditioningDoneSec < ps.conditioningTargetSec) {
    remainingWarmup = ps.conditioningTargetSec - ps.conditioningDoneSec;
  } else if (isPostBootWarmup()) {
    remainingWarmup = postBootWarmupSec() - uptimeSec();
  }
  jwInt(w, "preheat_remaining_s", (long)remainingWarmup);
  jwFloat(w, "mq135_tolerance", refReady ? ps.refTolerance : NAN, 2);
  jwInt(w, "last_day", ps.lastEvaluatedDay >= 0 ? (long)ps.lastEvaluatedDay + 1 : 0);
  jwBool(w, "last_day_complete", ps.lastEvaluatedDay >= 0 &&
         (ps.lastDayResult == DAY_WITHIN || ps.lastDayResult == DAY_DEVIATED));
  jwFloat(w, "last_day_delta", ps.lastDailyDeviation, 2);
  jwInt(w, "consecutive_days", (long)ps.consecutiveDeviation);
  jwBool(w, "quality_change", qualityChangeFlag());
  jwBool(w, "storage_ok", nvsOk);
  jwPrintf(w, "}");

  if (w.overflow) {
    Serial.println("Telemetry JSON overflow - publish skipped.");
    return;
  }
  Serial.println(jsonPayload);
  if (!mqttClient.publish(TELEMETRY_TOPIC, jsonPayload)) {
    Serial.println("Telemetry publishing failed!");
  }
}

// ============================================================================
// 23. MEASUREMENT CYCLE
// ============================================================================
void printCycleDiagnostics(MonitoringState state) {
  Serial.println();
  Serial.println("========== CYCLE ==========");
  Serial.printf("State: %s | %s\n", stateName(state), stateDetail);
  if (temperatureValid && humidityValid) {
    Serial.printf("T %.2f C (filt %.2f) | H %.2f %% (filt %.2f)\n",
                  (double)temperatureRaw, (double)temperatureFiltered,
                  (double)humidityRaw, (double)humidityFiltered);
  } else {
    Serial.println("DHT22: invalid reading");
  }
  if (!MQ135_ENABLED)        Serial.println("MQ135: DISABLED");
  else if (mq135SampleValid) Serial.printf("MQ135 median ADC: %d (raw counts, uncalibrated)\n", mq135Filtered);
  else                       Serial.printf("MQ135: INVALID (last median %d, streak %u)\n", mq135LastMedian, (unsigned)mq135InvalidStreak);
  if (ps.phase == PHASE_MONITORING) {
    Serial.printf("Ref %.2f +/- %.2f | day %ld | consecutive %lu | last day %s\n",
                  (double)ps.refMean, (double)ps.refTolerance, (long)ps.accDayIndex,
                  (unsigned long)ps.consecutiveDeviation, dayResultName(ps.lastDayResult));
  }
  Serial.println("===========================");
}

void completeMeasurementCycle() {
  if (MQ135_ENABLED) evaluateMQ135Burst(); else markMQ135Unavailable();
  readDHT22();
  serviceTimeStatus();
  advanceExperiment();
  MonitoringState state = computeMonitoringState();
  buildStateDetail(state);
  printCycleDiagnostics(state);
  updateOLED(state);
  publishTelemetry(state);
}

void serviceMeasurement(uint32_t nowMs) {
  if (!MQ135_ENABLED) {
    if (nowMs - lastBurstStartMs >= SAMPLE_INTERVAL_MS) {
      lastBurstStartMs = nowMs;
      completeMeasurementCycle();
    }
    return;
  }
  if (serviceMQ135Burst(nowMs)) completeMeasurementCycle();
}

void serviceCheckpoint(uint32_t nowMs) {
  if (psDirty && (nowMs - lastCheckpointMs >= CHECKPOINT_INTERVAL_MS)) saveStateNow();
}

// ============================================================================
// 24. SERIAL COMMANDS
// ============================================================================
void printStatus() {
  MonitoringState st = computeMonitoringState();
  buildStateDetail(st);
  Serial.println();
  Serial.println("------ STATUS ------");
  Serial.printf("Firmware %s | uptime %lu s | time %s | NVS %s\n", FIRMWARE_VERSION,
                (unsigned long)uptimeSec(), timeIsValid() ? "synced" : "NOT synced", nvsOk ? "ok" : "ERROR");
  Serial.printf("State: %s (%s)\n", stateName(st), stateDetail);
  Serial.printf("Phase %lu | conditioning %lu/%lu s | baseline target %lu s | day length %lu s\n",
                (unsigned long)ps.phase, (unsigned long)ps.conditioningDoneSec,
                (unsigned long)ps.conditioningTargetSec, (unsigned long)ps.baselineTargetSec,
                (unsigned long)ps.daySec);
  if (ps.phase == PHASE_MONITORING) {
    Serial.printf("Reference mean %.2f | std %.2f | tolerance %.2f | n=%lu\n",
                  (double)ps.refMean, (double)ps.refStd, (double)ps.refTolerance, (unsigned long)ps.refSampleCount);
    Serial.printf("Anchor epoch %lu | current day %ld | consecutive deviations %lu | latched %lu\n",
                  (unsigned long)ps.anchorEpoch, (long)ps.accDayIndex,
                  (unsigned long)ps.consecutiveDeviation, (unsigned long)ps.qualityLatched);
  }
  Serial.println("--------------------");
}

void printHistory() {
  Serial.printf("Daily history (%lu records)\n", (unsigned long)hist.count);
  for (uint32_t i = 0; i < hist.count; i++) {
    const DayRecord& r = hist.rec[i];
    Serial.printf("day %ld | %s | cov %.1f %% | mean %.2f | dev %.2f | T %.1f C | RH %.1f %%\n",
                  (long)r.dayIndex, dayResultName(r.result), (double)(r.coverage * 100.0f),
                  (double)r.mean, (double)r.deviation, (double)r.meanTempC, (double)r.meanHumidity);
  }
}

void printHelp() {
  Serial.println("Commands: HELP, STATUS, HISTORY, BASELINE_START,");
  Serial.println("          RESET_BASELINE (new experiment, keeps conditioning) + CONFIRM,");
  Serial.println("          FACTORY_RESET (also restarts conditioning, re-reads constants) + CONFIRM");
}

void handleCommand(const char* cmd, uint32_t nowMs) {
  if (pendingAction != PENDING_NONE && (int32_t)(nowMs - pendingDeadlineMs) > 0) pendingAction = PENDING_NONE;

  if (strcmp(cmd, "CONFIRM") == 0) {
    if (pendingAction == PENDING_RESET_BASELINE) resetExperiment(true);
    else if (pendingAction == PENDING_FACTORY_RESET) resetExperiment(false);
    else Serial.println("Nothing to confirm.");
    pendingAction = PENDING_NONE;
    return;
  }
  pendingAction = PENDING_NONE;   // any other command cancels a pending reset

  if (strcmp(cmd, "HELP") == 0) printHelp();
  else if (strcmp(cmd, "STATUS") == 0) printStatus();
  else if (strcmp(cmd, "HISTORY") == 0) printHistory();
  else if (strcmp(cmd, "BASELINE_START") == 0) {
    const char* reason = tryStartBaseline();
    if (reason) Serial.printf("Cannot start baseline: %s\n", reason);
  } else if (strcmp(cmd, "RESET_BASELINE") == 0) {
    pendingAction = PENDING_RESET_BASELINE;
    pendingDeadlineMs = nowMs + 20000;
    Serial.println("This ERASES the stored reference, daily data and history. Send CONFIRM within 20 s.");
  } else if (strcmp(cmd, "FACTORY_RESET") == 0) {
    pendingAction = PENDING_FACTORY_RESET;
    pendingDeadlineMs = nowMs + 20000;
    Serial.println("This ERASES everything incl. conditioning progress. Send CONFIRM within 20 s.");
  } else {
    Serial.println("Unknown command. Type HELP.");
  }
}

void serviceSerialCommands(uint32_t nowMs) {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        handleCommand(cmdBuf, nowMs);
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = (char)toupper((unsigned char)c);
    }
  }
}

// ============================================================================
// 25. SETUP / LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(500);   // one-time startup delay only

  Serial.println();
  Serial.println("==================================================");
  Serial.println("FOOD SPOILAGE MONITOR - FIXED HEALTHY REFERENCE V1.0");
  Serial.println("MQ-135 values are RAW ADC counts (uncalibrated)");
  Serial.println("==================================================");

  prefs.begin(NVS_NAMESPACE, false);
  loadPersistentState();

  dht.begin();
  analogReadResolution(12);
  analogSetPinAttenuation(MQ135_PIN, ADC_11db);

  initializeOLED();

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);

  configTime(0, 0, NTP_SERVER_PRIMARY, NTP_SERVER_SECONDARY);   // UTC epoch; starts when Wi-Fi is up

  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setKeepAlive(30);
  mqttClient.setSocketTimeout(5);
  mqttClient.setBufferSize(1400);

  lastBurstStartMs = millis() - SAMPLE_INTERVAL_MS;   // first cycle immediately
  lastCheckpointMs = millis();

  printStatus();
  printHelp();
  Serial.println("Initialization completed!");
}

void loop() {
  uint32_t nowMs = millis();
  serviceWiFi(nowMs);
  serviceMQTT(nowMs);
  serviceSerialCommands(nowMs);
  serviceMeasurement(nowMs);
  serviceCheckpoint(nowMs);
}
