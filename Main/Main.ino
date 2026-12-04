#include <Arduino.h>
#include <FastLED.h>
#include <NimBLEDevice.h>
#include "BluetoothSerial.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error "Le Bluetooth n'est pas activé sur cet ESP32."
#endif

// =========================================================================
// 1. CONFIGURATION MATÉRIELLE : SEGMENTS (Bikaleo pinout)
// =========================================================================
#define PX_GD_L         7   // Guidon Gauche (centre > extérieur)
#define PX_FA_L         18  // Fourche AV Gauche
#define PX_GD_R         7   // Guidon Droit (extérieur > centre)
#define PX_FA_R         18  // Fourche AV Droite

#define PX_HC_L         7   // Haut Cadre Gauche
#define PX_HC_R         7   // Haut Cadre Droit
#define PX_SYS          6   // Témoin Système (SYS)

#define PX_SCA          4   // Sous Cadre Avant Sol
#define PX_SEL          10  // Sous Selle (SEL)

#define PX_AR_L         29  // Arrière Gauche
#define PX_AR_R         29  // Arrière Droit

#define TOTAL_AV_L      (PX_GD_L + PX_FA_L)
#define TOTAL_AV_R      (PX_GD_R + PX_FA_R)
#define TOTAL_HC_L      (PX_HC_L)
#define TOTAL_HCR_SYS   (PX_HC_R + PX_SYS)
#define TOTAL_SCA       (PX_SCA)
#define TOTAL_SEL       (PX_SEL)
#define TOTAL_AR_L      (PX_AR_L)
#define TOTAL_AR_R      (PX_AR_R)

// =========================================================================
// 2. BROCHAGE HARDWARE (GPIO)
// =========================================================================
#define PIN_RMT_AV_L    13
#define PIN_RMT_AV_R    14
#define PIN_RMT_HC_L    22
#define PIN_RMT_HCR_SYS 25
#define PIN_RMT_SCA     4
#define PIN_RMT_SEL     2
#define PIN_RMT_AR_L    32
#define PIN_RMT_AR_R    33

#define PIN_HP_M        18  // Phare principal guidon
#define PIN_HP_C        19  // Feu de code
#define PIN_BUZ         21  // Buzzer passif (PWM)

#define PIN_SW_BRK      39  // Frein (Reed NO)
#define PIN_SW_WHL      35  // Roue (Reed NO)
#define PIN_SW_VIB      34  // Vibration (capteur à billes)

// =========================================================================
// 3. CONSTANTES, LEDS & BLUETOOTH
// =========================================================================
#define LED_TYPE          WS2815
#define COLOR_ORDER       RGB
#define WHEEL_CIRC_M      2.196f    // Roue 27.5"
#define MAX_SPEED_KMH     40.0f
#define SYS_MAX_BRIGHT    128
#define BLE_DEVICE_NAME   "Bikonect_Bike"

#define BRAKE_ACTIVE_HIGH 1
#define BUZ_FREQ_CONFIRM  2400
#define BUZ_PWM_RES_BITS  8

const unsigned long BLINK_PERIOD_MS   = 650;
const unsigned long ECO_RAMP_MS       = 1800;
const unsigned long SCA_FADEOUT_MS    = 3500;
const float TRON_DISTANCE_M           = 1.50f;
const unsigned long BRAKE_DEBOUNCE_MS = 35;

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

NimBLEServer* pServer = nullptr;
NimBLECharacteristic* pTxChar = nullptr;
NimBLECharacteristic* pRxChar = nullptr;
volatile bool bleConnected = false;

// --- Proximité montre (base conservée telle quelle) ---
BluetoothSerial SerialBT;
const char* TARGET_MAC = "78:02:b7:19:42:79";
int targetRssi = -127;
bool targetFound = false;
portMUX_TYPE rssiMux = portMUX_INITIALIZER_UNLOCKED;

String normMac(const char* raw) {
  String s(raw);
  s.toLowerCase();
  s.trim();
  return s;
}

// =========================================================================
// 4. ÉTATS GLOBAUX
// =========================================================================
enum OperatingMode {
  MODE_NORMAL,
  MODE_PRESET1,
  MODE_PRESET2,
  MODE_PRESET3,
  MODE_PRESET4,
  MODE_LAUNCH_CONTROL
};

enum LightMode { LIGHT_OFF, LIGHT_LOW, LIGHT_HIGH, LIGHT_INHIBIT };
enum BlinkerState { BLINK_NONE, BLINK_LEFT, BLINK_RIGHT };

enum LaunchControlState {
  LC_SELECT_TARGET,
  LC_VALIDATING_HOLD,
  LC_PREP_READY,
  LC_SECOND_HOLD,
  LC_RUNNING_TIMER,
  LC_FINISHED_ROLLING
};

OperatingMode currentOpMode = MODE_NORMAL;
LightMode currentLightMode = LIGHT_OFF;
BlinkerState currentBlinker = BLINK_NONE;
LaunchControlState lcState = LC_SELECT_TARGET;

uint8_t customBrightness = 255;
CRGB customColor = CRGB(255, 110, 0);
bool useCustomColor = false;
uint8_t musicPulseLevel = 0;
uint8_t musicEffectType = 1;

// Frein & clignotants
bool rawBrakeReading = false;
bool lastRawBrakeReading = false;
unsigned long lastBrakeDebounceMs = 0;
bool isBraking = false;
bool lastBrakeState = false;

unsigned long lastBlinkCycle = 0;
float blinkMinSpeedKmh = 0.0f;

// Vitesse, distance & roulage
volatile unsigned long lastWheelPulseMicros = 0;
volatile unsigned long wheelDeltaMicros = 0;
volatile unsigned long totalWheelRevs = 0;
volatile bool newWheelPulse = false;

float currentSpeedKmh = 0.0f;
float totalDistanceKm = 0.0f;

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
#define MAX_XMAS_DOTS 36
XmasDot xmasDots[MAX_XMAS_DOTS];
unsigned long vibChangeTimes[16];
uint8_t vibChangeHead = 0;
int lastVibPinState = HIGH;
float xmasScrollPos = 0.0f;
unsigned long lastXmasAnimMs = 0;

// Launch Control (C:LC)
unsigned long lcEnterMs = 0;
int lcTargetSpeedKmh = 40;
unsigned long lcBrakePressStartMs = 0;
unsigned long lcTimerStartMs = 0;
float lcRecordedSec = 0.0f;
bool lcShowingResult = false;
unsigned long lcResultShowUntilMs = 0;

// Buzzer passif non bloquant
unsigned long buzToneStopMillis = 0;

// Télémétrie & Horloge
unsigned long lastTelemetryFast = 0;
unsigned long lastClockTimestamp = 0;

// Buffers de réception (protégés par mutex)
String bleStreamBuffer = "";
portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;
String usbBuffer = "";

// =========================================================================
// 5. BUZZER PASSIF (PWM) & ISR ROUE
// =========================================================================
void playPassiveBuzzer(uint32_t freqHz, unsigned long durationMs) {
  ledcWriteTone(PIN_BUZ, freqHz);
  ledcWrite(PIN_BUZ, 128);
  buzToneStopMillis = millis() + durationMs;
}

void stopPassiveBuzzer() {
  ledcWriteTone(PIN_BUZ, 0);
  ledcWrite(PIN_BUZ, 0);
  buzToneStopMillis = 0;
}

void updatePassiveBuzzer() {
  if (buzToneStopMillis > 0 && millis() >= buzToneStopMillis) {
    stopPassiveBuzzer();
  }
}

void IRAM_ATTR onWheelPulse() {
  unsigned long now = micros();
  unsigned long delta = now - lastWheelPulseMicros;
  if (delta > 30000) {
    wheelDeltaMicros = delta;
    lastWheelPulseMicros = now;
    totalWheelRevs++;
    newWheelPulse = true;
  }
}

// =========================================================================
// 6. TÂCHE SCAN PROXIMITÉ (BASE CONSERVÉE SANS MODIFICATION)
// =========================================================================
void proximityScanTask(void* pvParameters) {
  (void)pvParameters;
  for (;;) {
    bool foundLocal = false;
    int rssiLocal = -127;

    BTScanResults* results = SerialBT.discover(5000);
    if (results) {
      for (int i = 0; i < results->getCount(); i++) {
        BTAdvertisedDevice* dev = results->getDevice(i);
        if (normMac(dev->getAddress().toString().c_str()) == TARGET_MAC) {
          rssiLocal = dev->getRSSI();
          foundLocal = true;
          break;
        }
      }
      SerialBT.discoverClear();
    }

    portENTER_CRITICAL(&rssiMux);
    targetFound = foundLocal;
    targetRssi = rssiLocal;
    portEXIT_CRITICAL(&rssiMux);

    if (foundLocal) {
      Serial.printf("MAC %s | RSSI: %d dBm\n", TARGET_MAC, rssiLocal);
    } else {
      Serial.printf("MAC %s | RSSI: non trouve\n", TARGET_MAC);
    }

    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

// =========================================================================
// 7. ÉMISSION AVEC '\n' (USB + NIMBLE TX NOTIFY)
// =========================================================================
void sendFrame(const String& frameBody) {
  String out = frameBody;
  if (!out.endsWith("\n")) {
    out += "\n";
  }
  Serial.print(out);
  if (bleConnected && pTxChar != nullptr) {
    pTxChar->setValue((const uint8_t*)out.c_str(), out.length());
    pTxChar->notify();
  }
}

void logDebug(const String& tag, const String& msg) {
  Serial.println("[" + tag + "] " + msg);
}

// =========================================================================
// 8. NIMBLE CALLBACKS & INITIALISATION
// =========================================================================
class BikeServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* server, NimBLEConnInfo& connInfo) override {
    bleConnected = true;
    logDebug("BLE", "Client connecté");
  }

  void onDisconnect(NimBLEServer* server, NimBLEConnInfo& connInfo, int reason) override {
    bleConnected = false;
    logDebug("BLE", "Client déconnecté, reprise advertising");
    NimBLEDevice::startAdvertising();
  }
};

class BikeRxCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* pCharacteristic, NimBLEConnInfo& connInfo) override {
    std::string rxValue = pCharacteristic->getValue();
    if (rxValue.empty()) return;

    portENTER_CRITICAL(&bleMux);
    bleStreamBuffer.concat(rxValue.c_str(), rxValue.length());
    portEXIT_CRITICAL(&bleMux);
  }
};

void initNimBLE() {
  NimBLEDevice::init(BLE_DEVICE_NAME);
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);

  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new BikeServerCallbacks());

  NimBLEService* pService = pServer->createService(SERVICE_UUID);

  pTxChar = pService->createCharacteristic(
      CHAR_TX_UUID,
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);

  pRxChar = pService->createCharacteristic(
      CHAR_RX_UUID,
      NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  pRxChar->setCallbacks(new BikeRxCallbacks());

  pService->start();

  NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setName(BLE_DEVICE_NAME);
  pAdvertising->start();

  logDebug("BLE", "NimBLE actif : " BLE_DEVICE_NAME);
}

// =========================================================================
// 9. MODES, PRESETS & COMMANDES
// =========================================================================
void enterNormalMode() {
  currentOpMode = MODE_NORMAL;
  lcShowingResult = false;
  sendFrame("mode:normal");
}

void enterLaunchControlMode() {
  currentOpMode = MODE_LAUNCH_CONTROL;
  lcState = LC_SELECT_TARGET;
  lcTargetSpeedKmh = 40;
  lcEnterMs = millis();
  lcShowingResult = false;
  sendFrame("mode:lc");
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

void processCommand(String cmd) {
  cmd.replace("\r", "");
  cmd.trim();
  if (cmd.length() == 0) return;
  logDebug("RX_CMD", cmd);

  // --- Lumière (L:) ---
  if (cmd == "L:OFF") {
    currentLightMode = LIGHT_OFF;
    sendFrame("light:false");
  }
  else if (cmd == "L:LOW") {
    currentLightMode = LIGHT_LOW;
    sendFrame("light:true");
  }
  else if (cmd == "L:HIGH") {
    currentLightMode = LIGHT_HIGH;
    sendFrame("light:true");
  }
  else if (cmd == "L:INHIBIT") {
    currentLightMode = LIGHT_INHIBIT;
    currentBlinker = BLINK_NONE;
    sendFrame("light:false");
  }
  else if (cmd == "L:LEFT") {
    if (currentLightMode != LIGHT_INHIBIT) {
      currentBlinker = BLINK_LEFT;
      lastBlinkCycle = millis();
      blinkMinSpeedKmh = currentSpeedKmh;
      sendFrame("bl:l");
    }
  }
  else if (cmd == "L:RIGHT") {
    if (currentLightMode != LIGHT_INHIBIT) {
      currentBlinker = BLINK_RIGHT;
      lastBlinkCycle = millis();
      blinkMinSpeedKmh = currentSpeedKmh;
      sendFrame("bl:r");
    }
  }
  else if (cmd == "L:STOP") {
    currentBlinker = BLINK_NONE;
    sendFrame("bl:false");
  }

  // --- Custom / Presets / Modes (C:) ---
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
    enterNormalMode();
  }
  else if (cmd == "C:P1") {
    currentOpMode = MODE_PRESET1;
    sendFrame("preset:1");
  }
  else if (cmd == "C:P2") {
    currentOpMode = MODE_PRESET2;
    tronCycleStartMs = millis();
    sendFrame("preset:2");
  }
  else if (cmd == "C:P3") {
    currentOpMode = MODE_PRESET3;
    lastXmasAnimMs = millis();
    sendFrame("preset:3");
  }
  else if (cmd == "C:P4") {
    currentOpMode = MODE_PRESET4;
    sendFrame("preset:4");
  }
  else if (cmd == "C:LC") {
    enterLaunchControlMode();
  }

  // --- Music (M:) ---
  else if (cmd == "A") musicPulseLevel = 255;
  else if (cmd == "a") musicPulseLevel = 115;
  else if (cmd == "B") musicPulseLevel = 215;
  else if (cmd == "b") musicPulseLevel = 95;
  else if (cmd == "C") musicPulseLevel = 190;
  else if (cmd == "c") musicPulseLevel = 80;
  else if (cmd == "1" || cmd == "2" || cmd == "3") {
    musicEffectType = (uint8_t)cmd.toInt();
    musicPulseLevel = 240;
  }

  // --- Data (Clo:timestamp) ---
  else if (cmd.startsWith("Clo:")) {
    lastClockTimestamp = (unsigned long)strtoul(cmd.substring(4).c_str(), nullptr, 10);
    logDebug("CLOCK", "Timestamp reçu : " + String(lastClockTimestamp));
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
// 10. CAPTEURS & TÉLÉMÉTRIE
// =========================================================================
bool readBrakePinRaw() {
  int raw = digitalRead(PIN_SW_BRK);
#if BRAKE_ACTIVE_HIGH
  return (raw == HIGH);
#else
  return (raw == LOW);
#endif
}

void handleLaunchControlBrakeEdge(bool pressed, unsigned long nowMs) {
  if (currentOpMode != MODE_LAUNCH_CONTROL) return;

  if (pressed) {
    lcBrakePressStartMs = nowMs;
  } else {
    unsigned long holdDuration = nowMs - lcBrakePressStartMs;

    if (lcState == LC_SELECT_TARGET) {
      if (holdDuration < 1000) {
        lcTargetSpeedKmh += 10;
        if (lcTargetSpeedKmh > 40) lcTargetSpeedKmh = 10;
        sendFrame("lc_target:" + String(lcTargetSpeedKmh));
      }
    }
    else if (lcState == LC_VALIDATING_HOLD) {
      lcState = LC_PREP_READY;
      sendFrame("lc_state:ready");
    }
    else if (lcState == LC_SECOND_HOLD) {
      lcState = LC_RUNNING_TIMER;
      lcTimerStartMs = nowMs;
      sendFrame("lc_state:running");
    }
  }
}

void updateSensorsAndTelemetry() {
  unsigned long now = millis();

  // 1. Frein avec anti-rebond
  bool sampleBrk = readBrakePinRaw();
  if (sampleBrk != lastRawBrakeReading) {
    lastRawBrakeReading = sampleBrk;
    lastBrakeDebounceMs = now;
  }
  if ((now - lastBrakeDebounceMs) >= BRAKE_DEBOUNCE_MS) {
    if (sampleBrk != isBraking) {
      isBraking = sampleBrk;
      handleLaunchControlBrakeEdge(isBraking, now);

      if (isBraking != lastBrakeState) {
        lastBrakeState = isBraking;
        if (currentLightMode == LIGHT_INHIBIT) {
          sendFrame("break:false");
        } else {
          sendFrame(isBraking ? "break:true" : "break:false");
        }
      }
    }
  }

  // Launch Control : maintien >= 1s
  if (currentOpMode == MODE_LAUNCH_CONTROL && isBraking) {
    unsigned long heldMs = now - lcBrakePressStartMs;
    if (lcState == LC_SELECT_TARGET && heldMs >= 1000) {
      lcState = LC_VALIDATING_HOLD;
      sendFrame("lc_state:validated");
    } else if (lcState == LC_PREP_READY && heldMs >= 35) {
      lcState = LC_SECOND_HOLD;
    }
  }

  // 2. Vibrations (SW-VIB) pour Preset 3 (< 2 changements en 1s)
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

  // 3. Impulsions roue (SW-WHL) : vitesse, distance & Tron (t = d / v)
  if (newWheelPulse) {
    newWheelPulse = false;
    unsigned long deltaUs = wheelDeltaMicros;
    if (deltaUs > 0) {
      float speedMs = WHEEL_CIRC_M / (deltaUs / 1000000.0f);
      currentSpeedKmh = speedMs * 3.6f;

      if (speedMs > 0.05f) {
        unsigned long computedMs = (unsigned long)((TRON_DISTANCE_M / speedMs) * 1000.0f);
        tronTransitMs = constrain(computedMs, 120UL, 8000UL);
      }
    }
    totalDistanceKm = (totalWheelRevs * WHEEL_CIRC_M) / 1000.0f;

    if (!isRolling) {
      isRolling = true;
      hasEverRolled = true;
      rollStateChangedMs = now;
    }
  }

  if ((micros() - lastWheelPulseMicros) > 2500000UL) {
    currentSpeedKmh = 0.0f;
    if (isRolling) {
      isRolling = false;
      rollStateChangedMs = now;
    }
  }

  // 4. Économie d'énergie (50% arrêt -> rampe 100% au roulage)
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
  if (currentLightMode == LIGHT_INHIBIT || currentLightMode == LIGHT_LOW) {
    scaFadeFactor = 0.0f;
  } else if (currentLightMode == LIGHT_HIGH) {
    scaFadeFactor = 1.0f;
  } else { // LIGHT_OFF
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
  }

  // 6. Arrêt automatique des clignotants (v_min + réaccélération adaptative)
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
      sendFrame("bl:false");
    }
  }

  // 7. Machine à états vitesse Launch Control
  if (currentOpMode == MODE_LAUNCH_CONTROL) {
    if (lcState == LC_RUNNING_TIMER) {
      if (currentSpeedKmh >= (float)lcTargetSpeedKmh) {
        lcRecordedSec = (now - lcTimerStartMs) / 1000.0f;
        lcShowingResult = true;
        lcResultShowUntilMs = now + 5000;
        lcState = LC_FINISHED_ROLLING;
        sendFrame("speed:" + String(lcRecordedSec, 1) + "s");
      }
    } else if (lcState == LC_FINISHED_ROLLING) {
      if (lcShowingResult && now >= lcResultShowUntilMs) {
        lcShowingResult = false;
      }
      if (!isRolling && currentSpeedKmh <= 0.1f) {
        enterNormalMode();
      }
    }
  }

  // 8. Télémétrie périodique
  if ((now - lastTelemetryFast) >= 2000) {
    lastTelemetryFast = now;
    if (currentOpMode == MODE_LAUNCH_CONTROL && lcShowingResult && now < lcResultShowUntilMs) {
      sendFrame("speed:" + String(lcRecordedSec, 1) + "s");
    } else {
      sendFrame("speed:" + String(currentSpeedKmh, 1));
    }
    sendFrame("distance:" + String(totalDistanceKm, 2));
  }
}

// =========================================================================
// 11. RENDU VISUEL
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

void renderSysGauge(bool forceRed, bool dimGreenMode) {
  int sysStartIdx = PX_HC_R;
  int sysLastIdx = TOTAL_HCR_SYS - 1;
  int speedBarCount = PX_SYS - 1;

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
      leds_AV_L[PX_GD_L + forkIdx] = c;
      leds_AV_R[PX_GD_R + forkIdx] = c;
    } else if (idx < PX_FA_L + PX_GD_L) {
      int gdIdx = idx - PX_FA_L;
      leds_AV_L[gdIdx] = c;
      setRightHandlebarPixel(gdIdx, c);
    } else if (idx < PX_FA_L + PX_GD_L + PX_HC_L) {
      int hcIdx = idx - (PX_FA_L + PX_GD_L);
      leds_HC_L[hcIdx] = c;
      leds_HCR_SYS[hcIdx] = c;
    } else if (idx < PX_FA_L + PX_GD_L + PX_HC_L + PX_SCA) {
      int scaIdx = idx - (PX_FA_L + PX_GD_L + PX_HC_L);
      leds_SCA[scaIdx] = c;
    } else {
      int arIdx = idx - (PX_FA_L + PX_GD_L + PX_HC_L + PX_SCA);
      leds_AR_L[arIdx] = c;
      leds_AR_R[arIdx] = c;
    }
  }

  fillSegment(leds_SEL, 0, PX_SEL, isBraking ? CRGB(255, 0, 0) : CRGB::Black);
  renderSysGauge(true, false);
}

void renderPreset3Christmas() {
  unsigned long now = millis();
  CRGB dimGreen = CRGB(0, 26, 0);

  fill_solid(leds_AV_L, TOTAL_AV_L, dimGreen);
  fill_solid(leds_AV_R, TOTAL_AV_R, dimGreen);
  fill_solid(leds_HC_L, TOTAL_HC_L, dimGreen);
  fill_solid(leds_HCR_SYS, PX_HC_R, dimGreen);
  fill_solid(leds_SCA, TOTAL_SCA, dimGreen);
  fill_solid(leds_SEL, TOTAL_SEL, dimGreen);
  fill_solid(leds_AR_L, TOTAL_AR_L, dimGreen);
  fill_solid(leds_AR_R, TOTAL_AR_R, dimGreen);

  float dtSec = (now - lastXmasAnimMs) / 1000.0f;
  lastXmasAnimMs = now;
  if (currentSpeedKmh > 0.5f) {
    xmasScrollPos += (currentSpeedKmh * 0.6f) * dtSec;
    int offset = ((int)xmasScrollPos) % 4;
    for (int i = offset; i < PX_AR_L; i += 4) {
      leds_AR_L[i] = CRGB(0, 90, 25);
      leds_AR_R[i] = CRGB(0, 90, 25);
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
      case 6: if (idx < TOTAL_AR_L) leds_AR_L[idx] = c; break;
      case 7: if (idx < TOTAL_AR_R) leds_AR_R[idx] = c; break;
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

void renderLaunchControl() {
  unsigned long now = millis();
  int sysStartIdx = PX_HC_R;

  if (lcState == LC_SELECT_TARGET) {
    unsigned long enterElapsed = now - lcEnterMs;
    uint8_t introBri = 0;
    if (enterElapsed < 800) {
      introBri = (uint8_t)map(enterElapsed, 0, 800, 0, 255);
    } else if (enterElapsed < 1600) {
      introBri = (uint8_t)map(enterElapsed, 800, 1600, 255, 40);
    } else {
      introBri = beatsin8(20, 25, 90);
    }

    CRGB w = CRGB(introBri, introBri, introBri);
    fill_solid(leds_AV_L, TOTAL_AV_L, w);
    fill_solid(leds_AV_R, TOTAL_AV_R, w);
    fill_solid(leds_HC_L, TOTAL_HC_L, w);
    fill_solid(leds_HCR_SYS, PX_HC_R, w);
    fill_solid(leds_SCA, TOTAL_SCA, w);
    fill_solid(leds_SEL, TOTAL_SEL, w);
    fill_solid(leds_AR_L, TOTAL_AR_L, w);
    fill_solid(leds_AR_R, TOTAL_AR_R, w);

    int selectedBars = constrain(lcTargetSpeedKmh / 10, 1, 4);
    for (int i = 0; i < PX_SYS; i++) {
      if (i < 4) {
        leds_HCR_SYS[sysStartIdx + i] = (i < selectedBars) ? CRGB(255, 180, 0) : CRGB(20, 20, 20);
      } else {
        leds_HCR_SYS[sysStartIdx + i] = CRGB::Black;
      }
    }
  }
  else if (lcState == LC_VALIDATING_HOLD || lcState == LC_PREP_READY || lcState == LC_SECOND_HOLD) {
    uint8_t breath = beatsin8(35, 70, 255);
    int step = (now / 65) % 6;

    auto paintScrollBreath = [&](CRGB* strip, int len) {
      for (int i = 0; i < len; i++) {
        uint8_t wave = (((i + step) % 6) < 3) ? breath : (uint8_t)(breath / 4);
        strip[i] = CRGB(wave, wave, wave);
      }
    };

    paintScrollBreath(leds_AV_L, TOTAL_AV_L);
    paintScrollBreath(leds_AV_R, TOTAL_AV_R);
    paintScrollBreath(leds_HC_L, TOTAL_HC_L);
    paintScrollBreath(leds_HCR_SYS, PX_HC_R);
    paintScrollBreath(leds_SCA, TOTAL_SCA);
    paintScrollBreath(leds_SEL, TOTAL_SEL);
    paintScrollBreath(leds_AR_L, TOTAL_AR_L);
    paintScrollBreath(leds_AR_R, TOTAL_AR_R);

    for (int i = 0; i < PX_SYS; i++) {
      leds_HCR_SYS[sysStartIdx + i] = CRGB(0, 255, 0);
    }
  }
  else if (lcState == LC_RUNNING_TIMER || lcState == LC_FINISHED_ROLLING) {
    int hyperStep = (now / 28) % 5;

    auto paintHyperBackward = [&](CRGB* strip, int len, bool invertDir) {
      for (int i = 0; i < len; i++) {
        int pos = invertDir ? ((len - 1 - i) + hyperStep) : (i + hyperStep);
        int mod = pos % 5;
        uint8_t v = (mod == 0) ? 255 : (mod == 1) ? 140 : (mod == 2) ? 45 : 0;
        strip[i] = CRGB(v, v, v);
      }
    };

    paintHyperBackward(leds_AV_L, TOTAL_AV_L, true);
    paintHyperBackward(leds_AV_R, TOTAL_AV_R, true);
    paintHyperBackward(leds_HC_L, TOTAL_HC_L, false);
    paintHyperBackward(leds_HCR_SYS, PX_HC_R, false);
    paintHyperBackward(leds_SCA, TOTAL_SCA, false);
    paintHyperBackward(leds_SEL, TOTAL_SEL, false);
    paintHyperBackward(leds_AR_L, TOTAL_AR_L, false);
    paintHyperBackward(leds_AR_R, TOTAL_AR_R, false);

    if (lcState == LC_FINISHED_ROLLING) {
      for (int i = 0; i < PX_SYS; i++) {
        leds_HCR_SYS[sysStartIdx + i] = CRGB(0, 255, 0);
      }
    } else {
      float ratio = constrain(currentSpeedKmh / (float)lcTargetSpeedKmh, 0.0f, 1.0f);
      int lit = (int)(ratio * PX_SYS);
      for (int i = 0; i < PX_SYS; i++) {
        leds_HCR_SYS[sysStartIdx + i] = (i < lit) ? CRGB::White : CRGB(15, 15, 15);
      }
    }
  }
}

void updateAllOutputs() {
  if (musicPulseLevel > 0) {
    musicPulseLevel = (musicPulseLevel > 8) ? (musicPulseLevel - 8) : 0;
  }

  if (currentLightMode == LIGHT_INHIBIT) {
    digitalWrite(PIN_HP_M, LOW);
    digitalWrite(PIN_HP_C, LOW);
    FastLED.setBrightness(255);
    FastLED.clear();
    int sysLastIdx = TOTAL_HCR_SYS - 1;
    bool blinkInhib = ((millis() / 500) % 2) == 0;
    leds_HCR_SYS[sysLastIdx] = blinkInhib ? CRGB(1, 0, 0) : CRGB::Black;
    FastLED.show();
    return;
  }

  updateHeadlightsHardware();

  float baseBri = (float)customBrightness * ecoBrightnessFactor;
  uint8_t finalBri = (uint8_t)constrain((int)baseBri, 10, 255);
  if (musicPulseLevel > 0) {
    finalBri = qadd8(finalBri / 2, musicPulseLevel / 2);
  }
  if (currentOpMode == MODE_LAUNCH_CONTROL) {
    finalBri = 255;
  }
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
    case MODE_LAUNCH_CONTROL:
      renderLaunchControl();
      break;
  }

  FastLED.show();
}

// =========================================================================
// 12. SETUP & LOOP
// =========================================================================
void setup() {
  Serial.begin(115200);
  SerialBT.begin("ESP32_RSSI", false);

  pinMode(PIN_HP_M, OUTPUT);
  pinMode(PIN_HP_C, OUTPUT);
  digitalWrite(PIN_HP_M, LOW);
  digitalWrite(PIN_HP_C, LOW);

  ledcAttach(PIN_BUZ, BUZ_FREQ_CONFIRM, BUZ_PWM_RES_BITS);
  stopPassiveBuzzer();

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

  tronCycleStartMs = millis();

  initNimBLE();

  xTaskCreatePinnedToCore(
      proximityScanTask,
      "ProximityScan",
      4096,
      nullptr,
      1,
      nullptr,
      0);
}

void loop() {
  pollInputs();
  updatePassiveBuzzer();
  updateSensorsAndTelemetry();
  updateAllOutputs();
}
