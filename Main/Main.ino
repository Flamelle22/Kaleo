#include <Arduino.h>
#include <FastLED.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include <math.h>

// =========================================================================
// 1. CONFIGURATION MATÉRIELLE : SEGMENTS SELON Bikaleo pinout (Pins & Segments)
// =========================================================================
#define PX_GD_L         7   // Guidon Gauche (centre > extérieur) : index 0..6
#define PX_FA_L         18  // Fourche AV Gauche (haut > bas)     : index 7..24
#define PX_GD_R         7   // Guidon Droit (extérieur > centre)  : index 0..6
#define PX_FA_R         18  // Fourche AV Droite (haut > bas)     : index 7..24

#define PX_HC_L         7   // Haut Cadre Gauche (haut > bas)
#define PX_HC_R         7   // Haut Cadre Droit (haut > bas)      : index 0..6
#define PX_SYS          6   // Témoin Système (guidon > selle)    : index 7..12

#define PX_SCA          4   // Sous Cadre Avant Sol (variable, 4 px par défaut)
#define PX_SEL          10  // Sous Selle (gauche > droite)

#define PX_AR_L         29  // Descente montant arrière gauche (haut > bas)
#define PX_AR_R         29  // Descente montant arrière droit (haut > bas)

// --- Totaux par canal RMT ---
#define TOTAL_AV_L      (PX_GD_L + PX_FA_L)
#define TOTAL_AV_R      (PX_GD_R + PX_FA_R)
#define TOTAL_HC_L      (PX_HC_L)
#define TOTAL_HCR_SYS   (PX_HC_R + PX_SYS)
#define TOTAL_SCA       (PX_SCA)
#define TOTAL_SEL       (PX_SEL)
#define TOTAL_AR_L      (PX_AR_L)
#define TOTAL_AR_R      (PX_AR_R)

// =========================================================================
// 2. BROCHAGE HARDWARE (GPIO) — Bikaleo pinout
// =========================================================================
#define PIN_RMT_AV_L    13  // LIGNE-AV-L (GD-L + FA-L)
#define PIN_RMT_AV_R    14  // LIGNE-AV-R (GD-D + FA-D)
#define PIN_RMT_HC_L    22  // HC-L
#define PIN_RMT_HCR_SYS 25  // HCR-SYS (HC-R + SYS)
#define PIN_RMT_SCA     4   // SCA (Sous Cadre Avant Sol)
#define PIN_RMT_SEL     2   // SEL (Sous Selle Gabarit)
#define PIN_RMT_AR_L    32  // LIGNE-AR-L
#define PIN_RMT_AR_R    33  // LIGNE-AR-R

#define PIN_HP_M        18  // Phare principal guidon (Front hpm-)
#define PIN_HP_C        19  // Feu de code guidon/fourche (Front hpc-)
#define PIN_BUZ         21  // Buzzer passif (Sur PCB centrale)

#define PIN_SW_BRK      39  // Capteur Frein Reed NO (GPIO 39 / VN)
#define PIN_SW_WHL      35  // Capteur Roue RPM Reed NO
#define PIN_SW_VIB      34  // Capteur passif Vibration Billes (NC / fronts)

// =========================================================================
// 3. CONSTANTES, LEDS & UUIDs BLE UART
// =========================================================================
#define LED_TYPE            WS2815
#define COLOR_ORDER         RGB
#define WHEEL_CIRC_M        2.196f    // Roue 27.5"
#define MAX_SPEED_KMH       40.0f
#define MIN_VALID_SPEED_KMH 2.0f      // Sous 2.0 km/h : vitesse forcée à 0.0 km/h
#define SYS_MAX_BRIGHT      128       // Luminosité max SYS (50%)
#define BLE_DEVICE_NAME     "Bikonect_Bike"

// Frein Reed NO : 1 = actif HIGH, 0 = actif LOW
#define BRAKE_ACTIVE_HIGH   1

// Anti-rebond roue : 160 ms (~49.4 km/h max sur 27.5")
const unsigned long WHEEL_MIN_DELTA_US     = 160000UL;
// Cadence clignotants (650 ms par cycle, fade-out inversé style Mazda)
const unsigned long BLINK_PERIOD_MS        = 650;
// Économie d'énergie & fade-out SCA
const unsigned long ECO_RAMP_MS            = 1800;
const unsigned long SCA_FADEOUT_MS         = 3500;
// Distance avant -> arrière pour Tron (C:P2)
const float TRON_DISTANCE_M                = 1.50f;
// Anti-rebond frein
const unsigned long BRAKE_DEBOUNCE_MS      = 35;

// Cheat code : 2 freins -> 4 tours de roue -> 3 freins en < 10 000 ms
const unsigned long CHEAT_WINDOW_MS        = 10000UL;
const unsigned long CHEAT_GREEN_MS         = 5000UL;

// Proximité montre en Bluetooth Classic BR/EDR (78:02:B7:19:42:79)
const uint8_t TARGET_WATCH_BDA[6]          = {0x78, 0x02, 0xB7, 0x19, 0x42, 0x79};
const int PROX_RSSI_THRESHOLD_DBM          = -75;
const float PROX_TX_POWER_1M_DBM           = -58.0f;
const float PROX_PATH_LOSS_N               = 2.2f;
const float PROX_AWAY_DIST_M               = 10.0f;

// Économie d'énergie : intervalles adaptatifs de découverte BR/EDR
const unsigned long BT_SCAN_IDLE_NEVER_MS   = 12000UL;
const unsigned long BT_SCAN_IN_RANGE_MS     = 6000UL;
const unsigned long BT_SCAN_ROLLING_LOST_MS = 2500UL;
const unsigned long BT_SCAN_STOPPED_LOST_MS = 10000UL;

// Cadence anti-spam des rapports périodiques (USB + BLE)
const unsigned long TELEMETRY_INTERVAL_MS    = 2000UL;
const unsigned long WATCH_REPORT_INTERVAL_MS = 4000UL;

// UUIDs BLE (Nordic UART Service)
#define SERVICE_UUID      "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_TX_UUID      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

CRGB leds_AV_L[TOTAL_AV_L];
CRGB leds_AV_R[TOTAL_AV_R];
CRGB leds_HC_L[TOTAL_HC_L];
CRGB leds_HCR_SYS[TOTAL_HCR_SYS];
CRGB leds_SCA[TOTAL_SCA];
CRGB leds_SEL[TOTAL_SEL];
CRGB leds_AR_L[TOTAL_AR_L];
CRGB leds_AR_R[TOTAL_AR_R];

BLEServer* pServer = nullptr;
BLECharacteristic* pTxChar = nullptr;
BLECharacteristic* pRxChar = nullptr;
volatile bool bleConnected = false;

// =========================================================================
// 4. ÉTATS GLOBAUX
// =========================================================================
enum OperatingMode {
  MODE_NORMAL,
  MODE_PRESET1,
  MODE_PRESET2,
  MODE_PRESET3,
  MODE_PRESET4
};

enum LightMode { LIGHT_OFF, LIGHT_LOW, LIGHT_HIGH, LIGHT_INHIBIT };
enum BlinkerState { BLINK_NONE, BLINK_LEFT, BLINK_RIGHT };

enum CheatStep {
  CHEAT_WAIT_BRAKE_1,
  CHEAT_WAIT_WHEEL_4,
  CHEAT_WAIT_BRAKE_2
};

OperatingMode currentOpMode = MODE_NORMAL;
LightMode currentLightMode = LIGHT_OFF;
BlinkerState currentBlinker = BLINK_NONE;

bool bikeUnlocked = true;
bool permanentUnlockActive = false;
unsigned long cheatGreenUntilMs = 0;
CheatStep cheatStep = CHEAT_WAIT_BRAKE_1;
unsigned long cheatWindowStartMs = 0;
int cheatBrakeCount = 0;
int cheatWheelCount = 0;

// Custom / Couleur / Luminosité
uint8_t customBrightness = 255;
CRGB customColor = CRGB(255, 110, 0);
bool useCustomColor = false;

// Frein & Freinage d'urgence
bool lastRawBrakeReading = false;
unsigned long lastBrakeDebounceMs = 0;
bool isBraking = false;
bool lastBrakeState = false;
unsigned long emergencyBrakeUntilMs = 0;

// Clignotants & arrêt auto adaptatif
unsigned long lastBlinkCycle = 0;
float blinkMinSpeedKmh = 0.0f;

// Vitesse, distance & roulage
volatile unsigned long lastWheelPulseMicros = 0;
volatile unsigned long wheelDeltaMicros = 0;
volatile unsigned long totalWheelRevs = 0;
volatile bool newWheelPulse = false;

float currentSpeedKmh = 0.0f;
float filteredSpeedKmh = 0.0f;
float totalDistanceKm = 0.0f;
float prevSpeedSampleKmh = 0.0f;
unsigned long prevSpeedSampleMs = 0;

bool hasEverRolled = false;
bool isRolling = false;
unsigned long rollStateChangedMs = 0;
float ecoBrightnessFactor = 0.50f;
float scaFadeFactor = 1.0f;

// Tron (C:P2)
unsigned long tronTransitMs = 2000;
unsigned long tronCycleStartMs = 0;

// Noël (C:P3)
struct XmasDot {
  bool active;
  uint8_t stripId;
  uint16_t index;
  CRGB color;
  unsigned long startMs;
};
#define MAX_XMAS_DOTS 48
XmasDot xmasDots[MAX_XMAS_DOTS];
unsigned long vibChangeTimes[16];
uint8_t vibChangeHead = 0;
int lastVibPinState = HIGH;
float xmasScrollPos = 0.0f;
unsigned long lastXmasAnimMs = 0;

// Proximité montre BR/EDR (78:02:B7:19:42:79)
volatile bool btDiscoveryRunning = false;
volatile bool watchEverDetected = false;
volatile bool watchDetectedThisScan = false;
volatile bool watchInRange = false;
volatile int lastWatchRssi = 0;
volatile unsigned long lastWatchSeenMs = 0;
volatile bool watchStateDirty = false;

bool lastReportedWatchInRange = false;
float estimatedWatchDistanceM = -1.0f;
unsigned long lastBtScanStartMs = 0;
unsigned long lastWatchReportMs = 0;
float distWithoutWatchM = 0.0f;
bool watchAwaySysAlertActive = false;
unsigned long watchAwaySysStartMs = 0;
const unsigned long WATCH_AWAY_SYS_DURATION_MS = 5000;

// Télémétrie & Horloge
unsigned long lastTelemetryFast = 0;
unsigned long lastClockTimestamp = 0;

// Buffers de réception (protégés par mutex)
String bleStreamBuffer = "";
portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;
String usbBuffer = "";

// =========================================================================
// 5. INTERRUPTIONS CAPTEURS (ISR)
// =========================================================================
void IRAM_ATTR onWheelPulse() {
  unsigned long now = micros();
  unsigned long delta = now - lastWheelPulseMicros;
  if (lastWheelPulseMicros == 0 || delta >= WHEEL_MIN_DELTA_US) {
    wheelDeltaMicros = delta;
    lastWheelPulseMicros = now;
    totalWheelRevs++;
    newWheelPulse = true;
  }
}

// =========================================================================
// 6. ÉMISSION SYSTÉMATIQUE AVEC '\n' SUR USB + BLE (SANS SPAM)
// =========================================================================
void sendLineBoth(const String& payload) {
  String out = payload;
  if (!out.endsWith("\n")) {
    out += "\n";
  }
  Serial.print(out);
  if (bleConnected && pTxChar != nullptr) {
    pTxChar->setValue((uint8_t*)out.c_str(), out.length());
    pTxChar->notify();
  }
}

void sendEventBoth(const String& tag, const String& msg) {
  sendLineBoth("[" + tag + "] " + msg);
}

// =========================================================================
// 7. CHEAT CODE : 2 FREINS -> 4 TOURS ROUE -> 3 FREINS (< 10s)
// =========================================================================
void resetCheatSequence() {
  cheatStep = CHEAT_WAIT_BRAKE_1;
  cheatWindowStartMs = 0;
  cheatBrakeCount = 0;
  cheatWheelCount = 0;
}

void triggerPermanentUnlockCheat(unsigned long nowMs) {
  permanentUnlockActive = true;
  bikeUnlocked = true;
  watchAwaySysAlertActive = false;
  distWithoutWatchM = 0.0f;
  cheatGreenUntilMs = nowMs + CHEAT_GREEN_MS;
  resetCheatSequence();
  if (btDiscoveryRunning) {
    esp_bt_gap_cancel_discovery();
  }
  sendLineBoth("unlock:perm");
  sendLineBoth("lock:false");
  sendEventBoth("CHEAT", "Déverrouillage permanent activé (5s vert)");
}

void onCheatBrakePress(unsigned long nowMs) {
  if (permanentUnlockActive) return;

  if (cheatWindowStartMs > 0 && (nowMs - cheatWindowStartMs) >= CHEAT_WINDOW_MS) {
    resetCheatSequence();
  }

  if (cheatStep == CHEAT_WAIT_BRAKE_1) {
    if (cheatBrakeCount == 0) {
      cheatWindowStartMs = nowMs;
    }
    cheatBrakeCount++;
    if (cheatBrakeCount >= 2) {
      cheatStep = CHEAT_WAIT_WHEEL_4;
      cheatWheelCount = 0;
    }
  } else if (cheatStep == CHEAT_WAIT_BRAKE_2) {
    cheatBrakeCount++;
    if (cheatBrakeCount >= 3 && (nowMs - cheatWindowStartMs) < CHEAT_WINDOW_MS) {
      triggerPermanentUnlockCheat(nowMs);
    }
  }
}

void onCheatWheelRev(unsigned long nowMs) {
  if (permanentUnlockActive) return;
  if (cheatStep != CHEAT_WAIT_WHEEL_4) return;

  if (cheatWindowStartMs > 0 && (nowMs - cheatWindowStartMs) >= CHEAT_WINDOW_MS) {
    resetCheatSequence();
    return;
  }

  cheatWheelCount++;
  if (cheatWheelCount >= 4) {
    cheatStep = CHEAT_WAIT_BRAKE_2;
    cheatBrakeCount = 0;
  }
}

// =========================================================================
// 8. DÉCOUVERTE BLUETOOTH CLASSIC (BR/EDR) ÉCONOME EN ÉNERGIE
// =========================================================================
float estimateDistanceFromRssi(int rssiDbm) {
  if (rssiDbm >= 0) return -1.0f;
  float exponent = (PROX_TX_POWER_1M_DBM - (float)rssiDbm) / (10.0f * PROX_PATH_LOSS_N);
  float dist = powf(10.0f, exponent);
  if (dist < 0.1f) dist = 0.1f;
  if (dist > 99.9f) dist = 99.9f;
  return dist;
}

void emitWatchReport(unsigned long nowMs, bool force) {
  if (!force && (nowMs - lastWatchReportMs) < WATCH_REPORT_INTERVAL_MS) {
    return;
  }
  lastWatchReportMs = nowMs;

  int rssiSnap = lastWatchRssi;
  bool seenSnap = watchDetectedThisScan;
  bool everSnap = watchEverDetected;
  bool nearSnap = watchInRange;

  estimatedWatchDistanceM = (everSnap && rssiSnap < 0)
                              ? estimateDistanceFromRssi(rssiSnap)
                              : -1.0f;

  String distStr = (estimatedWatchDistanceM >= 0.0f)
                       ? (String(estimatedWatchDistanceM, 1) + "m")
                       : "n/a";
  String report = "watch:seen=" + String(seenSnap ? "1" : "0") +
                  ",ever=" + String(everSnap ? "1" : "0") +
                  ",near=" + String(nearSnap ? "1" : "0") +
                  ",rssi=" + String(rssiSnap) +
                  ",dist=" + distStr +
                  ",away_m=" + String(distWithoutWatchM, 1) +
                  ",lock=" + String(bikeUnlocked ? "false" : "true");
  sendLineBoth(report);
}

void btGapCallback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param) {
  if (event == ESP_BT_GAP_DISC_RES_EVT) {
    if (memcmp(param->disc_res.bda, TARGET_WATCH_BDA, 6) == 0) {
      int rssi = -127;
      for (int i = 0; i < param->disc_res.num_prop; i++) {
        if (param->disc_res.prop[i].type == ESP_BT_GAP_DEV_PROP_RSSI) {
          rssi = *(int8_t*)(param->disc_res.prop[i].val);
          break;
        }
      }

      watchDetectedThisScan = true;
      watchEverDetected = true;
      lastWatchRssi = rssi;
      lastWatchSeenMs = millis();
      watchInRange = (rssi >= PROX_RSSI_THRESHOLD_DBM);
      watchStateDirty = true;

      esp_bt_gap_cancel_discovery();
    }
  }
  else if (event == ESP_BT_GAP_DISC_STATE_CHANGED_EVT) {
    if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STARTED) {
      btDiscoveryRunning = true;
    } else if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) {
      btDiscoveryRunning = false;
      watchStateDirty = true;
    }
  }
}

void updateWatchProximityScan(unsigned long nowMs) {
  if (watchStateDirty) {
    watchStateDirty = false;
    if (watchInRange) {
      distWithoutWatchM = 0.0f;
      if (watchAwaySysAlertActive) {
        watchAwaySysAlertActive = false;
        sendLineBoth("prox:ok");
      }
    }
    if (watchInRange != lastReportedWatchInRange) {
      lastReportedWatchInRange = watchInRange;
      emitWatchReport(nowMs, true);
    }
  }

  if (bleConnected || permanentUnlockActive) {
    if (btDiscoveryRunning) {
      esp_bt_gap_cancel_discovery();
    }
    emitWatchReport(nowMs, false);
    return;
  }

  unsigned long intervalMs = BT_SCAN_IDLE_NEVER_MS;
  if (watchEverDetected) {
    if (watchInRange) {
      intervalMs = BT_SCAN_IN_RANGE_MS;
    } else {
      intervalMs = isRolling ? BT_SCAN_ROLLING_LOST_MS : BT_SCAN_STOPPED_LOST_MS;
    }
  }

  if (!btDiscoveryRunning && (nowMs - lastBtScanStartMs) >= intervalMs) {
    lastBtScanStartMs = nowMs;
    watchDetectedThisScan = false;
    esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 1, 0);
  }

  if (watchEverDetected && watchInRange && (nowMs - lastWatchSeenMs > 14000UL)) {
    watchInRange = false;
    distWithoutWatchM = 0.0f;
    if (lastReportedWatchInRange) {
      lastReportedWatchInRange = false;
      emitWatchReport(nowMs, true);
    }
  }

  emitWatchReport(nowMs, false);
}

// =========================================================================
// 9. CALLBACKS BLE SERVER & CHARACTERISTIC (DUAL-MODE BLUEDROID)
// =========================================================================
class BikeServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* server) override {
    bleConnected = true;
    bikeUnlocked = true;
    watchAwaySysAlertActive = false;
    distWithoutWatchM = 0.0f;
    if (btDiscoveryRunning) {
      esp_bt_gap_cancel_discovery();
    }
    sendLineBoth("lock:false");
    sendEventBoth("BLE", "Client connecté");
  }

  void onDisconnect(BLEServer* server) override {
    bleConnected = false;
    sendEventBoth("BLE", "Client déconnecté");
    BLEDevice::startAdvertising();
  }
};

class BikeRxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCharacteristic) override {
    String rxValue = pCharacteristic->getValue();
    if (rxValue.length() == 0) return;

    portENTER_CRITICAL(&bleMux);
    bleStreamBuffer += rxValue;
    portEXIT_CRITICAL(&bleMux);
  }
};

void initDualBluetooth() {
  BLEDevice::init(BLE_DEVICE_NAME);
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, ESP_PWR_LVL_N0);
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_N0);
  esp_bredr_tx_power_set(ESP_PWR_LVL_N0, ESP_PWR_LVL_N0);

  esp_bt_gap_register_callback(btGapCallback);
  esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);

  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new BikeServerCallbacks());

  BLEService* pService = pServer->createService(SERVICE_UUID);

  pTxChar = pService->createCharacteristic(
      CHAR_TX_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  pTxChar->addDescriptor(new BLE2902());

  pRxChar = pService->createCharacteristic(
      CHAR_RX_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pRxChar->setCallbacks(new BikeRxCallbacks());

  pService->start();

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(false);
  pAdvertising->setMinInterval(0x0140);
  pAdvertising->setMaxInterval(0x01E0);
  BLEDevice::startAdvertising();

  sendEventBoth("BT", "Dual-Mode actif (BLE UART + BR/EDR Eco)");
}

// =========================================================================
// 10. PARSING DES COMMANDES (DÉLIMITÉES PAR '\n')
// =========================================================================
void processCommand(String cmd) {
  cmd.replace("\r", "");
  cmd.trim();
  if (cmd.length() == 0) return;
  sendEventBoth("RX", cmd);

  // --- Lumière (L:) ---
  if (cmd == "L:OFF") {
    currentLightMode = LIGHT_OFF;
    sendLineBoth("light:false");
  }
  else if (cmd == "L:LOW") {
    currentLightMode = LIGHT_LOW;
    sendLineBoth("light:true");
  }
  else if (cmd == "L:HIGH") {
    currentLightMode = LIGHT_HIGH;
    sendLineBoth("light:true");
  }
  else if (cmd == "L:INHIBIT") {
    currentLightMode = LIGHT_INHIBIT;
    currentBlinker = BLINK_NONE;
    sendLineBoth("light:false");
  }
  else if (cmd == "L:LEFT") {
    if (currentLightMode != LIGHT_INHIBIT) {
      currentBlinker = BLINK_LEFT;
      lastBlinkCycle = millis();
      blinkMinSpeedKmh = currentSpeedKmh;
      sendLineBoth("bl:l");
    }
  }
  else if (cmd == "L:RIGHT") {
    if (currentLightMode != LIGHT_INHIBIT) {
      currentBlinker = BLINK_RIGHT;
      lastBlinkCycle = millis();
      blinkMinSpeedKmh = currentSpeedKmh;
      sendLineBoth("bl:r");
    }
  }
  else if (cmd == "L:STOP") {
    currentBlinker = BLINK_NONE;
    sendLineBoth("bl:false");
  }

  // --- Custom / Presets (C:) ---
  else if (cmd.startsWith("C:COL:")) {
    String hexStr = cmd.substring(6);
    hexStr.trim();
    if (hexStr.startsWith("#")) hexStr.remove(0, 1);
    if (hexStr.length() == 6) {
      long hexVal = strtol(hexStr.c_str(), nullptr, 16);
      uint8_t r = (hexVal >> 16) & 0xFF;
      uint8_t g = (hexVal >> 8) & 0xFF;
      uint8_t b = hexVal & 0xFF;
      customColor = CRGB(r, g, b);
      useCustomColor = true;
    }
  }
  else if (cmd.startsWith("C:BRI:")) {
    int bri = cmd.substring(6).toInt();
    customBrightness = (uint8_t)constrain(bri, 0, 255);
  }
  else if (cmd == "C:N") {
    currentOpMode = MODE_NORMAL;
    sendLineBoth("mode:normal");
  }
  else if (cmd == "C:P1") {
    currentOpMode = MODE_PRESET1;
    sendLineBoth("preset:1");
  }
  else if (cmd == "C:P2") {
    currentOpMode = MODE_PRESET2;
    tronCycleStartMs = millis();
    sendLineBoth("preset:2");
  }
  else if (cmd == "C:P3") {
    currentOpMode = MODE_PRESET3;
    lastXmasAnimMs = millis();
    sendLineBoth("preset:3");
  }
  else if (cmd == "C:P4") {
    currentOpMode = MODE_PRESET4;
    sendLineBoth("preset:4");
  }

  // --- Data (Clo:timestamp) ---
  else if (cmd.startsWith("Clo:")) {
    lastClockTimestamp = (unsigned long)strtoul(cmd.substring(4).c_str(), nullptr, 10);
    sendEventBoth("CLOCK", "ts=" + String(lastClockTimestamp));
  }
}

void pollInputs() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      processCommand(usbBuffer);
      usbBuffer = "";
    } else if (c != '\r') {
      usbBuffer += c;
    }
  }

  String pendingBle = "";
  portENTER_CRITICAL(&bleMux);
  pendingBle = bleStreamBuffer;
  bleStreamBuffer = "";
  portEXIT_CRITICAL(&bleMux);

  static String bleLineAccumulator = "";
  if (pendingBle.length() > 0) {
    bleLineAccumulator += pendingBle;
    int delimIdx = bleLineAccumulator.indexOf('\n');
    while (delimIdx != -1) {
      String line = bleLineAccumulator.substring(0, delimIdx);
      bleLineAccumulator.remove(0, delimIdx + 1);
      processCommand(line);
      delimIdx = bleLineAccumulator.indexOf('\n');
    }
  }
}

// =========================================================================
// 11. CAPTEURS, AUTOMATISMES & TÉLÉMÉTRIE
// =========================================================================
bool readBrakePinRaw() {
  int raw = digitalRead(PIN_SW_BRK);
#if BRAKE_ACTIVE_HIGH
  return (raw == HIGH);
#else
  return (raw == LOW);
#endif
}

void spawnChristmasDots(unsigned long nowMs) {
  struct StripInfo { uint8_t id; uint16_t len; };
  StripInfo strips[] = {
    {0, TOTAL_AV_L}, {1, TOTAL_AV_R}, {2, TOTAL_HC_L},
    {3, PX_HC_R},    {4, TOTAL_SCA},  {5, TOTAL_SEL},
    {6, TOTAL_AR_L}, {7, TOTAL_AR_R}
  };

  uint8_t chosenHue = random8();
  CRGB dotColor = CHSV(chosenHue, 255, 255);

  for (int s = 0; s < 8; s++) {
    uint16_t startOffset = random(0, 3);
    for (uint16_t idx = startOffset; idx < strips[s].len; idx += 3) {
      for (int k = 0; k < MAX_XMAS_DOTS; k++) {
        if (!xmasDots[k].active) {
          xmasDots[k].active = true;
          xmasDots[k].stripId = strips[s].id;
          xmasDots[k].index = idx;
          xmasDots[k].color = dotColor;
          xmasDots[k].startMs = nowMs;
          break;
        }
      }
    }
  }
}

void updateSensorsAndTelemetry() {
  unsigned long now = millis();

  if (!permanentUnlockActive && cheatWindowStartMs > 0 && (now - cheatWindowStartMs) >= CHEAT_WINDOW_MS) {
    resetCheatSequence();
  }

  updateWatchProximityScan(now);

  // 1. Lecture frein avec anti-rebond
  bool sampleBrk = readBrakePinRaw();
  if (sampleBrk != lastRawBrakeReading) {
    lastRawBrakeReading = sampleBrk;
    lastBrakeDebounceMs = now;
  }
  if ((now - lastBrakeDebounceMs) >= BRAKE_DEBOUNCE_MS) {
    if (sampleBrk != isBraking) {
      isBraking = sampleBrk;

      if (isBraking) {
        onCheatBrakePress(now);
      }

      if (isBraking != lastBrakeState) {
        lastBrakeState = isBraking;
        if (currentLightMode == LIGHT_INHIBIT) {
          sendLineBoth("break:false");
        } else {
          sendLineBoth(isBraking ? "break:true" : "break:false");
        }
      }
    }
  }

  // 2. Lecture vibrations (SW-VIB) pour Preset 3 (Noël)
  int vibPin = digitalRead(PIN_SW_VIB);
  if (vibPin != lastVibPinState) {
    lastVibPinState = vibPin;
    vibChangeTimes[vibChangeHead] = now;
    vibChangeHead = (vibChangeHead + 1) % 16;

    int changesLastSec = 0;
    for (int i = 0; i < 16; i++) {
      if (vibChangeTimes[i] > 0 && (now - vibChangeTimes[i]) <= 1000) {
        changesLastSec++;
      }
    }
    if (currentOpMode == MODE_PRESET3 && changesLastSec < 2) {
      spawnChristmasDots(now);
    }
  }

  // 3. Impulsions roue (SW-WHL) : vitesse < 2.0 km/h forcée à 0.0 km/h
  if (newWheelPulse) {
    newWheelPulse = false;
    unsigned long deltaUs = wheelDeltaMicros;
    if (deltaUs >= WHEEL_MIN_DELTA_US) {
      float speedMs = WHEEL_CIRC_M / (deltaUs / 1000000.0f);
      float rawSpeedKmh = speedMs * 3.6f;

      if (rawSpeedKmh < MIN_VALID_SPEED_KMH) {
        filteredSpeedKmh = 0.0f;
        currentSpeedKmh = 0.0f;
      } else {
        bool plausibleJump = true;
        if (filteredSpeedKmh < 6.0f && (rawSpeedKmh - filteredSpeedKmh) > 12.0f) {
          plausibleJump = false;
        }

        if (rawSpeedKmh <= 65.0f && plausibleJump) {
          if (filteredSpeedKmh < MIN_VALID_SPEED_KMH) {
            filteredSpeedKmh = rawSpeedKmh;
          } else {
            filteredSpeedKmh = (0.80f * filteredSpeedKmh) + (0.20f * rawSpeedKmh);
          }
          currentSpeedKmh = (filteredSpeedKmh < MIN_VALID_SPEED_KMH) ? 0.0f : filteredSpeedKmh;

          if (currentSpeedKmh >= MIN_VALID_SPEED_KMH && speedMs > 0.2f) {
            unsigned long computedMs = (unsigned long)((TRON_DISTANCE_M / speedMs) * 1000.0f);
            tronTransitMs = constrain(computedMs, 180UL, 8000UL);
          }
        }
      }
    }

    totalDistanceKm = (totalWheelRevs * WHEEL_CIRC_M) / 1000.0f;
    onCheatWheelRev(now);

    if (currentSpeedKmh >= MIN_VALID_SPEED_KMH) {
      if (!isRolling) {
        isRolling = true;
        hasEverRolled = true;
        rollStateChangedMs = now;
      }

      if (!permanentUnlockActive && watchEverDetected && !watchInRange) {
        distWithoutWatchM += WHEEL_CIRC_M;
        if (distWithoutWatchM >= PROX_AWAY_DIST_M && !watchAwaySysAlertActive) {
          watchAwaySysAlertActive = true;
          watchAwaySysStartMs = now;
          sendLineBoth("prox:away_10m");
        }
      }
    }
  }

  if (watchAwaySysAlertActive && (!watchEverDetected || watchInRange || permanentUnlockActive)) {
    watchAwaySysAlertActive = false;
    distWithoutWatchM = 0.0f;
  } else if (watchAwaySysAlertActive && (now - watchAwaySysStartMs) >= WATCH_AWAY_SYS_DURATION_MS) {
    watchAwaySysAlertActive = false;
    distWithoutWatchM = 0.0f;
  }

  // Détection de l'arrêt (> 2.5 s sans impulsion roue)
  if ((micros() - lastWheelPulseMicros) > 2500000UL) {
    currentSpeedKmh = 0.0f;
    filteredSpeedKmh = 0.0f;
    if (isRolling) {
      isRolling = false;
      rollStateChangedMs = now;
    }
  }

  // 4. Économie d'énergie (50% arrêt -> rampe progressive vers 100% au roulage)
  if (!hasEverRolled || !isRolling) {
    ecoBrightnessFactor = 0.50f;
  } else {
    unsigned long rollElapsed = now - rollStateChangedMs;
    if (rollElapsed >= ECO_RAMP_MS) {
      ecoBrightnessFactor = 1.0f;
    } else {
      ecoBrightnessFactor = 0.50f + 0.50f * ((float)rollElapsed / (float)ECO_RAMP_MS);
    }
  }

  // 5. Éclairage sol avant SCA
  if (currentLightMode == LIGHT_INHIBIT) {
    scaFadeFactor = 0.0f;
  } else if (currentLightMode == LIGHT_HIGH) {
    scaFadeFactor = 1.0f;
  } else if (currentLightMode == LIGHT_OFF) {
    if (!hasEverRolled || !isRolling) {
      scaFadeFactor = 1.0f;
    } else {
      unsigned long rollElapsed = now - rollStateChangedMs;
      if (rollElapsed >= SCA_FADEOUT_MS) {
        scaFadeFactor = 0.0f;
      } else {
        scaFadeFactor = 1.0f - ((float)rollElapsed / (float)SCA_FADEOUT_MS);
      }
    }
  } else {
    scaFadeFactor = 0.0f;
  }

  // 6. Freinage d'urgence (sans jamais envoyer emergencycall)
  if ((now - prevSpeedSampleMs) >= 100) {
    float dtSec = (now - prevSpeedSampleMs) / 1000.0f;
    float decelKmhPerSec = (prevSpeedSampleKmh - currentSpeedKmh) / dtSec;
    if (prevSpeedSampleKmh >= 10.0f && decelKmhPerSec >= 18.0f && currentLightMode != LIGHT_INHIBIT) {
      emergencyBrakeUntilMs = now + 2500;
    }
    prevSpeedSampleKmh = currentSpeedKmh;
    prevSpeedSampleMs = now;
  }

  // 7. Arrêt automatique des clignotants
  if (currentBlinker != BLINK_NONE) {
    if (currentSpeedKmh < blinkMinSpeedKmh) {
      blinkMinSpeedKmh = currentSpeedKmh;
    }
    float deltaBoost = currentSpeedKmh - blinkMinSpeedKmh;
    bool shouldAutoCancel = (blinkMinSpeedKmh < 5.0f)
                              ? (deltaBoost >= 10.0f)
                              : (deltaBoost >= 5.0f);
    if (shouldAutoCancel) {
      currentBlinker = BLINK_NONE;
      sendLineBoth("bl:false");
    }
  }

  // 8. Télémétrie périodique non-spammante (USB + BLE)
  if ((now - lastTelemetryFast) >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryFast = now;
    sendLineBoth("speed:" + String(currentSpeedKmh, 1));
    sendLineBoth("distance:" + String(totalDistanceKm, 2));
  }
}

// =========================================================================
// 12. AFFICHAGE PAR SEGMENT & MODES
// =========================================================================
void fillSegment(CRGB* strip, int startIdx, int count, CRGB color) {
  for (int i = startIdx; i < startIdx + count; i++) {
    strip[i] = color;
  }
}

void setRightHandlebarPixel(int logicalFromCenter, CRGB color) {
  int physicalIdx = (PX_GD_R - 1) - logicalFromCenter;
  if (physicalIdx >= 0 && physicalIdx < PX_GD_R) {
    leds_AV_R[physicalIdx] = color;
  }
}

void fillAllStripsSolid(CRGB color) {
  fill_solid(leds_AV_L, TOTAL_AV_L, color);
  fill_solid(leds_AV_R, TOTAL_AV_R, color);
  fill_solid(leds_HC_L, TOTAL_HC_L, color);
  fill_solid(leds_HCR_SYS, TOTAL_HCR_SYS, color);
  fill_solid(leds_SCA, TOTAL_SCA, color);
  fill_solid(leds_SEL, TOTAL_SEL, color);
  fill_solid(leds_AR_L, TOTAL_AR_L, color);
  fill_solid(leds_AR_R, TOTAL_AR_R, color);
}

void updateHeadlightsHardware() {
  if (currentLightMode == LIGHT_INHIBIT) {
    digitalWrite(PIN_HP_M, LOW);
    digitalWrite(PIN_HP_C, LOW);
    return;
  }
  if (currentLightMode == LIGHT_OFF) {
    digitalWrite(PIN_HP_M, LOW);
    digitalWrite(PIN_HP_C, LOW);
  } else if (currentLightMode == LIGHT_LOW) {
    digitalWrite(PIN_HP_M, LOW);
    digitalWrite(PIN_HP_C, HIGH);
  } else if (currentLightMode == LIGHT_HIGH) {
    digitalWrite(PIN_HP_M, HIGH);
    digitalWrite(PIN_HP_C, HIGH);
  }
}

void renderSysGauge(bool forceRed, bool dimGreenMode) {
  int sysStartIdx = PX_HC_R;
  int sysLastIdx = TOTAL_HCR_SYS - 1;
  int speedBarCount = PX_SYS - 1;

  if (watchAwaySysAlertActive && !permanentUnlockActive && watchEverDetected && !watchInRange) {
    bool blinkRed = ((millis() / 160) % 2) == 0;
    CRGB sysRed = blinkRed ? CRGB(255, 0, 0) : CRGB::Black;
    for (int i = 0; i < PX_SYS; i++) {
      leds_HCR_SYS[sysStartIdx + i] = sysRed;
    }
    return;
  }

  if (forceRed) {
    for (int i = 0; i < PX_SYS; i++) {
      leds_HCR_SYS[sysStartIdx + i] = CRGB(220, 0, 0);
    }
    return;
  }

  if (dimGreenMode && currentSpeedKmh <= 0.5f) {
    for (int i = 0; i < PX_SYS; i++) {
      leds_HCR_SYS[sysStartIdx + i] = CRGB(0, 26, 0);
    }
    return;
  }

  if (speedBarCount > 0) {
    float clampedSpeed = constrain(currentSpeedKmh, 0.0f, MAX_SPEED_KMH);
    int litPixels = map((int)(clampedSpeed * 10), 0, (int)(MAX_SPEED_KMH * 10), 0, speedBarCount);
    uint8_t bri = (currentLightMode != LIGHT_OFF) ? (SYS_MAX_BRIGHT / 2) : SYS_MAX_BRIGHT;

    for (int i = 0; i < speedBarCount; i++) {
      if (i < litPixels) {
        uint8_t hue = map(i, 0, speedBarCount, 160, 0);
        leds_HCR_SYS[sysStartIdx + i] = CHSV(hue, 255, bri);
      } else {
        leds_HCR_SYS[sysStartIdx + i] = dimGreenMode ? CRGB(0, 20, 0) : CRGB::Black;
      }
    }
  }

  if (currentOpMode == MODE_NORMAL || currentOpMode == MODE_PRESET4) {
    if (currentLightMode == LIGHT_OFF) {
      leds_HCR_SYS[sysLastIdx] = CRGB::Black;
    } else if (currentLightMode == LIGHT_LOW) {
      leds_HCR_SYS[sysLastIdx] = CRGB(0, 255, 0).nscale8(128);
    } else if (currentLightMode == LIGHT_HIGH) {
      leds_HCR_SYS[sysLastIdx] = CRGB(0, 0, 255).nscale8(128);
    }
  } else {
    leds_HCR_SYS[sysLastIdx] = dimGreenMode ? CRGB(0, 20, 0) : CRGB::Black;
  }
}

void renderNormalMode() {
  CRGB markerCol = useCustomColor ? customColor : CRGB(255, 110, 0);
  CRGB whiteDrv = CRGB(245, 245, 245);
  CRGB colorRed50 = CRGB(255, 0, 0).nscale8(128);
  CRGB colorRed100 = CRGB(255, 0, 0);

  if (currentLightMode == LIGHT_OFF) {
    fillSegment(leds_AV_L, 0, TOTAL_AV_L, whiteDrv);
    fillSegment(leds_AV_R, 0, TOTAL_AV_R, whiteDrv);
    fillSegment(leds_HC_L, 0, PX_HC_L, CRGB::Black);
    fillSegment(leds_HCR_SYS, 0, PX_HC_R, CRGB::Black);
  } else {
    int halfForkL = PX_FA_L / 2;
    int halfForkR = PX_FA_R / 2;

    fillSegment(leds_AV_L, 0, PX_GD_L, whiteDrv);
    fillSegment(leds_AV_L, PX_GD_L, halfForkL, whiteDrv);
    fillSegment(leds_AV_L, PX_GD_L + halfForkL, PX_FA_L - halfForkL, markerCol);

    fillSegment(leds_AV_R, 0, PX_GD_R, whiteDrv);
    fillSegment(leds_AV_R, PX_GD_R, halfForkR, whiteDrv);
    fillSegment(leds_AV_R, PX_GD_R + halfForkR, PX_FA_R - halfForkR, markerCol);

    fillSegment(leds_HC_L, 0, PX_HC_L, markerCol);
    fillSegment(leds_HCR_SYS, 0, PX_HC_R, markerCol);
  }

  CRGB rearIdle = (currentLightMode == LIGHT_OFF) ? CRGB::Black : colorRed50;
  CRGB rearFinal = isBraking ? colorRed100 : rearIdle;
  fillSegment(leds_AR_L, 0, PX_AR_L, rearFinal);
  fillSegment(leds_AR_R, 0, PX_AR_R, rearFinal);
  fillSegment(leds_SEL, 0, PX_SEL, isBraking ? colorRed100 : CRGB::Black);

  uint8_t scaBri = (uint8_t)(constrain(scaFadeFactor, 0.0f, 1.0f) * 255.0f);
  fillSegment(leds_SCA, 0, PX_SCA, CRGB(scaBri, scaBri, scaBri));

  if (currentBlinker != BLINK_NONE) {
    unsigned long elapsed = (millis() - lastBlinkCycle) % BLINK_PERIOD_MS;
    uint8_t fadeVal = map(elapsed, 0, BLINK_PERIOD_MS, 255, 0);
    CRGB blinkColor = CHSV(28, 255, fadeVal);

    if (currentBlinker == BLINK_LEFT) {
      fillSegment(leds_AV_L, 0, TOTAL_AV_L, blinkColor);
      fillSegment(leds_HC_L, 0, PX_HC_L, blinkColor);
      fillSegment(leds_AR_L, 0, PX_AR_L, blinkColor);
    } else if (currentBlinker == BLINK_RIGHT) {
      fillSegment(leds_AV_R, 0, TOTAL_AV_R, blinkColor);
      fillSegment(leds_HCR_SYS, 0, PX_HC_R, blinkColor);
      fillSegment(leds_AR_R, 0, PX_AR_R, blinkColor);
    }
  }

  if (millis() < emergencyBrakeUntilMs) {
    bool flashEmerg = ((millis() / 110) % 2) == 0;
    CRGB emergCol = flashEmerg ? CRGB(255, 0, 0) : CRGB::Black;
    fillSegment(leds_AR_L, 0, PX_AR_L, emergCol);
    fillSegment(leds_AR_R, 0, PX_AR_R, emergCol);
    fillSegment(leds_SEL, 0, PX_SEL, emergCol);
  }

  renderSysGauge(false, false);
}

void renderPreset1Cyberpunk() {
  CRGB colGreen = CRGB(0, 255, 70);
  CRGB colPurple = CRGB(170, 0, 255);
  uint8_t wave = beatsin8(24, 0, 255);

  CRGB forkTone = blend(colPurple, colGreen, wave / 3);
  CRGB barTone = blend(colGreen, colPurple, wave / 3);
  CRGB cA = blend(colGreen, colPurple, wave);
  CRGB cB = blend(colPurple, colGreen, wave);

  for (int i = 0; i < PX_GD_L; i++) {
    uint8_t phase = sin8((i * 28) - (millis() / 8));
    CRGB gCol = blend(barTone, cA, phase / 2);
    leds_AV_L[i] = gCol;
    setRightHandlebarPixel(i, gCol);
  }
  for (int i = 0; i < PX_FA_L; i++) {
    uint8_t phase = sin8((i * 18) - (millis() / 8));
    CRGB fCol = blend(forkTone, cB, phase / 2);
    leds_AV_L[PX_GD_L + i] = fCol;
    leds_AV_R[PX_GD_R + i] = fCol;
  }

  int halfHC = PX_HC_L / 2;
  fillSegment(leds_HC_L, 0, halfHC, cA);
  fillSegment(leds_HC_L, halfHC, PX_HC_L - halfHC, cB);
  fillSegment(leds_HCR_SYS, 0, halfHC, cB);
  fillSegment(leds_HCR_SYS, halfHC, PX_HC_R - halfHC, cA);

  fillSegment(leds_SCA, 0, PX_SCA, forkTone);

  int halfAR = PX_AR_L / 2;
  fillSegment(leds_AR_L, 0, halfAR, cA);
  fillSegment(leds_AR_L, halfAR, PX_AR_L - halfAR, cB);
  fillSegment(leds_AR_R, 0, halfAR, cB);
  fillSegment(leds_AR_R, halfAR, PX_AR_R - halfAR, cA);

  uint8_t scrollStep = (millis() / 160) % 2;
  int centerLeft = (PX_SEL / 2) - 1;
  int centerRight = PX_SEL / 2;
  for (int offset = 0; offset < (PX_SEL / 2); offset++) {
    CRGB selCol = (((offset + scrollStep) % 2) == 0) ? colPurple : colGreen;
    if (centerLeft - offset >= 0) leds_SEL[centerLeft - offset] = selCol;
    if (centerRight + offset < PX_SEL) leds_SEL[centerRight + offset] = selCol;
  }

  renderSysGauge(false, false);
}

void renderPreset2Tron() {
  FastLED.clear();

  const int TOTAL_PATH = PX_FA_L + PX_GD_L + PX_HC_L + PX_SCA + PX_AR_L;
  unsigned long elapsed = millis() - tronCycleStartMs;
  if (tronTransitMs == 0) tronTransitMs = 2000;
  float progress = (float)(elapsed % tronTransitMs) / (float)tronTransitMs;
  int headPos = (int)(progress * (TOTAL_PATH + 10));

  for (int offset = 0; offset < 10; offset++) {
    int idx = headPos - offset;
    if (idx < 0 || idx >= TOTAL_PATH) continue;

    uint8_t redVal = (offset < 4) ? 255 : (uint8_t)map(offset, 4, 9, 210, 15);
    CRGB c = CRGB(redVal, 0, 0);

    if (idx < PX_FA_L) {
      int forkIdx = (PX_FA_L - 1) - idx;
      if (forkIdx >= 0 && forkIdx < PX_FA_L) leds_AV_L[PX_GD_L + forkIdx] = c;
      if (forkIdx >= 0 && forkIdx < PX_FA_R) leds_AV_R[PX_GD_R + forkIdx] = c;
    } else if (idx < PX_FA_L + PX_GD_L) {
      int gdIdx = idx - PX_FA_L;
      if (gdIdx >= 0 && gdIdx < PX_GD_L) leds_AV_L[gdIdx] = c;
      setRightHandlebarPixel(gdIdx, c);
    } else if (idx < PX_FA_L + PX_GD_L + PX_HC_L) {
      int hcIdx = idx - (PX_FA_L + PX_GD_L);
      if (hcIdx >= 0 && hcIdx < PX_HC_L) leds_HC_L[hcIdx] = c;
      if (hcIdx >= 0 && hcIdx < PX_HC_R) leds_HCR_SYS[hcIdx] = c;
    } else if (idx < PX_FA_L + PX_GD_L + PX_HC_L + PX_SCA) {
      int scaIdx = idx - (PX_FA_L + PX_GD_L + PX_HC_L);
      if (scaIdx >= 0 && scaIdx < PX_SCA) leds_SCA[scaIdx] = c;
    } else {
      int arIdx = idx - (PX_FA_L + PX_GD_L + PX_HC_L + PX_SCA);
      if (arIdx >= 0 && arIdx < PX_AR_L) leds_AR_L[arIdx] = c;
      if (arIdx >= 0 && arIdx < PX_AR_R) leds_AR_R[arIdx] = c;
    }
  }

  fillSegment(leds_SEL, 0, PX_SEL, isBraking ? CRGB(255, 0, 0) : CRGB::Black);
  renderSysGauge(true, false);
}

void renderPreset3Christmas() {
  unsigned long now = millis();
  CRGB dimGreen = CRGB(0, 26, 0);

  fillAllStripsSolid(dimGreen);

  float dtSec = (now - lastXmasAnimMs) / 1000.0f;
  lastXmasAnimMs = now;
  if (currentSpeedKmh >= MIN_VALID_SPEED_KMH) {
    xmasScrollPos += (currentSpeedKmh * 0.6f) * dtSec;
    int offset = ((int)xmasScrollPos) % 4;
    for (int i = offset; i < PX_AR_L; i += 4) {
      leds_AR_L[i] = CRGB(0, 95, 25);
    }
    for (int i = offset; i < PX_AR_R; i += 4) {
      leds_AR_R[i] = CRGB(0, 95, 25);
    }
  }

  for (int k = 0; k < MAX_XMAS_DOTS; k++) {
    if (!xmasDots[k].active) continue;
    unsigned long age = now - xmasDots[k].startMs;
    if (age >= 1000) {
      xmasDots[k].active = false;
      continue;
    }
    uint8_t blendAmt = (uint8_t)map(age, 0, 1000, 255, 0);
    CRGB c = blend(dimGreen, xmasDots[k].color, blendAmt);
    uint16_t idx = xmasDots[k].index;

    switch (xmasDots[k].stripId) {
      case 0: if (idx < TOTAL_AV_L) leds_AV_L[idx] = c; break;
      case 1: if (idx < TOTAL_AV_R) leds_AV_R[idx] = c; break;
      case 2: if (idx < TOTAL_HC_L) leds_HC_L[idx] = c; break;
      case 3: if (idx < PX_HC_R)    leds_HCR_SYS[idx] = c; break;
      case 4: if (idx < TOTAL_SCA)  leds_SCA[idx] = c; break;
      case 5: if (idx < TOTAL_SEL)  leds_SEL[idx] = c; break;
      case 6: if (idx < PX_AR_L)    leds_AR_L[idx] = c; break;
      case 7: if (idx < PX_AR_R)    leds_AR_R[idx] = c; break;
    }
  }

  renderSysGauge(false, true);
}

void renderPreset4Strobe() {
  bool strobeOn = ((millis() / 100) % 2) == 0;
  CRGB col = strobeOn ? CRGB::White : CRGB::Black;

  fill_solid(leds_AV_L, TOTAL_AV_L, col);
  fill_solid(leds_AV_R, TOTAL_AV_R, col);
  fill_solid(leds_HC_L, TOTAL_HC_L, col);
  fill_solid(leds_HCR_SYS, PX_HC_R, col);
  fill_solid(leds_SCA, TOTAL_SCA, col);
  fill_solid(leds_SEL, TOTAL_SEL, col);
  fill_solid(leds_AR_L, TOTAL_AR_L, col);
  fill_solid(leds_AR_R, TOTAL_AR_R, col);

  renderSysGauge(false, false);
}

void updateAllOutputs() {
  unsigned long now = millis();

  if (cheatGreenUntilMs > 0 && now < cheatGreenUntilMs) {
    FastLED.setBrightness(255);
    fillAllStripsSolid(CRGB(0, 255, 0));
    FastLED.show();
    return;
  } else if (cheatGreenUntilMs > 0 && now >= cheatGreenUntilMs) {
    cheatGreenUntilMs = 0;
  }

  if (currentLightMode == LIGHT_INHIBIT) {
    digitalWrite(PIN_HP_M, LOW);
    digitalWrite(PIN_HP_C, LOW);
    FastLED.setBrightness(255);
    FastLED.clear();
    int sysLastIdx = TOTAL_HCR_SYS - 1;
    bool blinkInhib = ((now / 500) % 2) == 0;
    leds_HCR_SYS[sysLastIdx] = blinkInhib ? CRGB(1, 0, 0) : CRGB::Black;
    FastLED.show();
    return;
  }

  updateHeadlightsHardware();

  float baseBri = (float)customBrightness * ecoBrightnessFactor;
  uint8_t finalBri = (uint8_t)constrain((int)baseBri, 10, 255);
  FastLED.setBrightness(finalBri);

  switch (currentOpMode) {
    case MODE_NORMAL:
      renderNormalMode();
      break;
    case MODE_PRESET1:
      renderPreset1Cyberpunk();
      break;
    case MODE_PRESET2:
      renderPreset2Tron();
      break;
    case MODE_PRESET3:
      renderPreset3Christmas();
      break;
    case MODE_PRESET4:
      renderPreset4Strobe();
      break;
  }

  FastLED.show();
}

// =========================================================================
// 13. SETUP & LOOP
// =========================================================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_HP_M, OUTPUT);
  pinMode(PIN_HP_C, OUTPUT);
  digitalWrite(PIN_HP_M, LOW);
  digitalWrite(PIN_HP_C, LOW);

  pinMode(PIN_SW_BRK, INPUT);
  pinMode(PIN_SW_WHL, INPUT);
  pinMode(PIN_SW_VIB, INPUT);

  lastVibPinState = digitalRead(PIN_SW_VIB);
  for (int i = 0; i < MAX_XMAS_DOTS; i++) xmasDots[i].active = false;
  for (int i = 0; i < 16; i++) vibChangeTimes[i] = 0;

  attachInterrupt(digitalPinToInterrupt(PIN_SW_WHL), onWheelPulse, FALLING);

  FastLED.addLeds<LED_TYPE, PIN_RMT_AV_L, COLOR_ORDER>(leds_AV_L, TOTAL_AV_L);
  FastLED.addLeds<LED_TYPE, PIN_RMT_AV_R, COLOR_ORDER>(leds_AV_R, TOTAL_AV_R);
  FastLED.addLeds<LED_TYPE, PIN_RMT_HC_L, COLOR_ORDER>(leds_HC_L, TOTAL_HC_L);
  FastLED.addLeds<LED_TYPE, PIN_RMT_HCR_SYS, COLOR_ORDER>(leds_HCR_SYS, TOTAL_HCR_SYS);
  FastLED.addLeds<LED_TYPE, PIN_RMT_SCA, COLOR_ORDER>(leds_SCA, TOTAL_SCA);
  FastLED.addLeds<LED_TYPE, PIN_RMT_SEL, COLOR_ORDER>(leds_SEL, TOTAL_SEL);
  FastLED.addLeds<LED_TYPE, PIN_RMT_AR_L, COLOR_ORDER>(leds_AR_L, TOTAL_AR_L);
  FastLED.addLeds<LED_TYPE, PIN_RMT_AR_R, COLOR_ORDER>(leds_AR_R, TOTAL_AR_R);

  FastLED.clear();
  FastLED.show();

  prevSpeedSampleMs = millis();
  tronCycleStartMs = millis();

  initDualBluetooth();
}

void loop() {
  pollInputs();
  updateSensorsAndTelemetry();
  updateAllOutputs();
}