#include <Arduino.h>
#include <FastLED.h>
#include <NimBLEDevice.h>

// =========================================================================
// 1. CONFIGURATION MATÉRIELLE : SEGMENTS SELON Bikaleo_pinout.csv
// =========================================================================
#define PX_GD_L         7   // Guidon Gauche
#define PX_FA_L         18  // Fourche AV Gauche
#define PX_GD_R         7   // Guidon Droit
#define PX_FA_R         18  // Fourche AV Droite

#define PX_HC_L         7   // Haut Cadre Gauche (hcl)
#define PX_HC_R         7   // Haut Cadre Droit (hcr)
#define PX_SYS          6   // Témoin Système (SYS : 5 jauge vitesse + 1 témoin)

#define PX_SCA          4   // Sous Cadre Avant Sol (variable, 4 px par défaut)
#define PX_SEL          10  // Sous Selle (sel)

#define PX_AR_L         29  // Descente AR-G (arl)
#define PX_AR_R         29  // Descente AR-D (arr)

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
// 2. BROCHAGE HARDWARE (GPIO) — Bikaleo_pinout.csv
// =========================================================================
#define PIN_RMT_AV_L    13
#define PIN_RMT_AV_R    14
#define PIN_RMT_HC_L    22
#define PIN_RMT_HCR_SYS 25
#define PIN_RMT_SCA     4
#define PIN_RMT_SEL     2
#define PIN_RMT_AR_L    32
#define PIN_RMT_AR_R    33

#define PIN_HP_M        18  // Phare principal guidon (Front hpm-)
#define PIN_HP_C        19  // Feu de code guidon/fourche (Front hpc-)
#define PIN_HP_J        5   // Feux de jour / DRL (Non utilisé dans pinout)
#define PIN_HP_R        15  // LED HP Rouges 12V (Non utilisé dans pinout)
#define PIN_EXT_12      27  // Port charge 12V externe -> Sirène
#define PIN_BUZ         21  // Buzzer passif (Sur PCB centrale)
#define PIN_RL_PWR      23  // Relais Self-Latch (Non utilisé dans pinout)

#define PIN_SW_BOX      36  // Capteur Boîtier Reed NO (Non utilisé dans pinout)
#define PIN_SW_BRK      39  // Capteur Frein Reed NO (GPIO 39 / VN)
#define PIN_SW_VIB      34  // Capteur passif Vibration Billes
#define PIN_SW_WHL      35  // Capteur Roue RPM Reed NO

// =========================================================================
// 3. CONSTANTES, LEDS & UUIDs NIMBLE
// =========================================================================
#define LED_TYPE        WS2815
#define COLOR_ORDER     RGB
#define WHEEL_CIRC_M    2.196f    // Roue 27.5"
#define MAX_SPEED_KMH   40.0f
#define SYS_MAX_BRIGHT  128       // Luminosité max 50% (128/255)
#define BLE_DEVICE_NAME "Bikonect_Bike"

// Frein Reed NO (1 = actif HIGH, 0 = actif LOW)
#define BRAKE_ACTIVE_HIGH 1

// Cadence clignotants (650 ms par cycle)
const unsigned long BLINK_PERIOD_MS = 650;

// Buzzer passif (PWM)
#define BUZ_FREQ_CONFIRM 2400
#define BUZ_PWM_RES_BITS 8

// UUIDs BLE (Nordic UART Service par défaut)
#define SERVICE_UUID    "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_RX_UUID    "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_TX_UUID    "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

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

enum LightMode { LIGHT_OFF, LIGHT_LOW, LIGHT_HIGH, LIGHT_INHIBIT };
enum BlinkerState { BLINK_NONE, BLINK_LEFT, BLINK_RIGHT };

LightMode currentLightMode = LIGHT_OFF;
BlinkerState currentBlinker = BLINK_NONE;

uint8_t customBrightness = 255;
CRGB customColor = CRGB(255, 110, 0);
bool useCustomColor = false;
int activePreset = 0;

// Réactivité musique (M:)
uint8_t musicPulseLevel = 0;
String musicEffectMode = "default";

bool isBraking = false;
bool lastBrakeState = false;

// Clignotants
unsigned long lastBlinkCycle = 0;

// Vitesse & Télémétrie
volatile unsigned long lastWheelPulseMicros = 0;
volatile unsigned long wheelDeltaMicros = 0;
volatile unsigned long totalWheelRevs = 0;
volatile bool newWheelPulse = false;

float currentSpeedKmh = 0.0f;
float totalDistanceKm = 0.0f;
unsigned long lastTelemetryFast = 0;

// Horloge reçue via Clo:timestamp
unsigned long lastClockTimestamp = 0;

// Buzzer passif non bloquant
unsigned long buzToneStopMillis = 0;

// Buffers de réception (déclarés globalement et protégés par mutex)
String bleStreamBuffer = "";
portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;
String usbBuffer = "";

// =========================================================================
// 4. BUZZER PASSIF (PWM)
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

// =========================================================================
// 5. INTERRUPTIONS CAPTEURS (ISR)
// =========================================================================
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
// 6. ÉMISSION VERS APP / SÉRIE
// =========================================================================
void sendRawFrame(const String& payload) {
  Serial.print(payload);
  if (bleConnected && pTxChar != nullptr) {
    pTxChar->setValue((const uint8_t*)payload.c_str(), payload.length());
    pTxChar->notify();
  }
}

void logDebug(const String& tag, const String& msg) {
  Serial.println("[" + tag + "] " + msg);
}

// =========================================================================
// 7. CALLBACKS NIMBLE SERVER & CHARACTERISTIC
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

bool readBrakeSwitch() {
  int raw = digitalRead(PIN_SW_BRK);
#if BRAKE_ACTIVE_HIGH
  return (raw == HIGH);
#else
  return (raw == LOW);
#endif
}

// =========================================================================
// 8. TRAITEMENT DES COMMANDES (SANS MODE ALARME)
// =========================================================================
void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  logDebug("RX_CMD", cmd);

  // --- Sirène / verrouillage simple (sans mode alarme) ---
  if (cmd == "S:LOCK") {
    playPassiveBuzzer(BUZ_FREQ_CONFIRM, 90);
    sendRawFrame("lock:true");
  }
  else if (cmd == "S:UNLOCK") {
    digitalWrite(PIN_EXT_12, LOW);
    stopPassiveBuzzer();
    sendRawFrame("lock:false");
  }
  else if (cmd == "S:TOGLOCK") {
    playPassiveBuzzer(BUZ_FREQ_CONFIRM, 90);
    sendRawFrame("lock:false");
  }
  else if (cmd == "S:ARM_ON") {
    digitalWrite(PIN_EXT_12, HIGH);
  }
  else if (cmd == "S:ARM_OFF") {
    digitalWrite(PIN_EXT_12, LOW);
    stopPassiveBuzzer();
  }

  // --- Lumière (L:) ---
  else if (cmd == "L:OFF") {
    currentLightMode = LIGHT_OFF;
    sendRawFrame("light:false");
  }
  else if (cmd == "L:LOW") {
    currentLightMode = LIGHT_LOW;
    sendRawFrame("light:true");
  }
  else if (cmd == "L:HIGH") {
    currentLightMode = LIGHT_HIGH;
    sendRawFrame("light:true");
  }
  else if (cmd == "L:INHIBIT") {
    currentLightMode = LIGHT_INHIBIT;
    currentBlinker = BLINK_NONE;
    digitalWrite(PIN_HP_R, LOW);
  }
  else if (cmd == "L:LEFT") {
    if (currentLightMode != LIGHT_INHIBIT) {
      currentBlinker = BLINK_LEFT;
      lastBlinkCycle = millis();
      sendRawFrame("bl:l");
    }
  }
  else if (cmd == "L:RIGHT") {
    if (currentLightMode != LIGHT_INHIBIT) {
      currentBlinker = BLINK_RIGHT;
      lastBlinkCycle = millis();
      sendRawFrame("bl:r");
    }
  }
  else if (cmd == "L:STOP") {
    currentBlinker = BLINK_NONE;
    sendRawFrame("bl:false");
  }

  // --- Custom (C:) ---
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
  else if (cmd == "C:P1" || cmd == "C:P2" || cmd == "C:P3" || cmd == "C:P4") {
    activePreset = cmd.substring(3).toInt();
    if (activePreset == 1) {
      currentLightMode = LIGHT_OFF;
      useCustomColor = false;
      customBrightness = 255;
    } else if (activePreset == 2) {
      currentLightMode = LIGHT_LOW;
      useCustomColor = false;
      customBrightness = 200;
    } else if (activePreset == 3) {
      currentLightMode = LIGHT_HIGH;
      useCustomColor = false;
      customBrightness = 255;
    } else if (activePreset == 4) {
      useCustomColor = true;
      customColor = CRGB(255, 0, 85);
      customBrightness = 255;
    }
  }

  // --- Music (M:) ---
  else if (cmd == "A") musicPulseLevel = 255;
  else if (cmd == "a") musicPulseLevel = 110;
  else if (cmd == "B") musicPulseLevel = 220;
  else if (cmd == "b") musicPulseLevel = 95;
  else if (cmd == "C") musicPulseLevel = 200;
  else if (cmd == "c") musicPulseLevel = 80;
  else if (cmd == "2003-02-01") {
    musicEffectMode = "react_2003_02_01";
    musicPulseLevel = 255;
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
    if (c == '\r') continue;
    usbBuffer += c;
    if (usbBuffer.endsWith("S:LOCK") || usbBuffer.endsWith("S:UNLOCK") ||
        usbBuffer.endsWith("S:TOGLOCK") || usbBuffer.endsWith("S:ARM_ON") ||
        usbBuffer.endsWith("S:ARM_OFF") || usbBuffer.endsWith("L:OFF") ||
        usbBuffer.endsWith("L:LOW") || usbBuffer.endsWith("L:HIGH") ||
        usbBuffer.endsWith("L:INHIBIT") || usbBuffer.endsWith("L:LEFT") ||
        usbBuffer.endsWith("L:RIGHT") || usbBuffer.endsWith("L:STOP") ||
        usbBuffer.endsWith("C:P1") || usbBuffer.endsWith("C:P2") ||
        usbBuffer.endsWith("C:P3") || usbBuffer.endsWith("C:P4") ||
        usbBuffer.endsWith("2003-02-01") ||
        usbBuffer == "A" || usbBuffer == "a" ||
        usbBuffer == "B" || usbBuffer == "b" ||
        usbBuffer == "C" || usbBuffer == "c") {
      processCommand(usbBuffer);
      usbBuffer = "";
    }
  }
  if (usbBuffer.length() > 0 &&
      (usbBuffer.startsWith("C:COL:") || usbBuffer.startsWith("C:BRI:") || usbBuffer.startsWith("Clo:"))) {
    if (usbBuffer.length() >= 12) {
      processCommand(usbBuffer);
      usbBuffer = "";
    }
  }

  String pendingBle = "";
  portENTER_CRITICAL(&bleMux);
  pendingBle = bleStreamBuffer;
  bleStreamBuffer = "";
  portEXIT_CRITICAL(&bleMux);

  if (pendingBle.length() > 0) {
    pendingBle.replace("\r", "");
    processCommand(pendingBle);
  }
}

// =========================================================================
// 9. AFFICHAGE ET TÉLÉMÉTRIE
// =========================================================================
void fillSegment(CRGB* strip, int startIdx, int count, CRGB color) {
  for (int i = startIdx; i < startIdx + count; i++) {
    strip[i] = color;
  }
}

void updateAllOutputs() {
  if (musicPulseLevel > 0) {
    musicPulseLevel = (musicPulseLevel > 8) ? (musicPulseLevel - 8) : 0;
  }

  uint8_t effectiveBri = (musicPulseLevel > 0)
                             ? (uint8_t)qadd8(customBrightness / 2, musicPulseLevel / 2)
                             : customBrightness;
  FastLED.setBrightness(effectiveBri);

  // Inhibition totale (stop inclus)
  if (currentLightMode == LIGHT_INHIBIT) {
    digitalWrite(PIN_HP_M, LOW);
    digitalWrite(PIN_HP_C, LOW);
    FastLED.clear();
    int sysLastIdx = TOTAL_HCR_SYS - 1;
    bool blinkInhib = ((millis() / 500) % 2) == 0;
    leds_HCR_SYS[sysLastIdx] = blinkInhib ? CRGB(1, 0, 0) : CRGB::Black;
    FastLED.show();
    return;
  }

  // Phares actifs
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

  CRGB baseColor = useCustomColor ? customColor : CRGB(255, 110, 0);
  CRGB colorRed50 = CRGB(255, 0, 0).nscale8(128);
  CRGB colorRed100 = CRGB(255, 0, 0);
  CRGB colorRearIdle = (currentLightMode == LIGHT_OFF) ? CRGB::Black : colorRed50;
  CRGB colorRearFinal = isBraking ? colorRed100 : colorRearIdle;

  fillSegment(leds_AV_L, 0, TOTAL_AV_L, (currentLightMode == LIGHT_OFF && !useCustomColor) ? CRGB::White : baseColor);
  fillSegment(leds_AV_R, 0, TOTAL_AV_R, (currentLightMode == LIGHT_OFF && !useCustomColor) ? CRGB::White : baseColor);

  fillSegment(leds_HC_L, 0, PX_HC_L, (currentLightMode == LIGHT_OFF && !useCustomColor) ? CRGB::Black : baseColor);
  fillSegment(leds_HCR_SYS, 0, PX_HC_R, (currentLightMode == LIGHT_OFF && !useCustomColor) ? CRGB::Black : baseColor);

  fillSegment(leds_AR_L, 0, PX_AR_L, colorRearFinal);
  fillSegment(leds_AR_R, 0, PX_AR_R, colorRearFinal);

  fillSegment(leds_SCA, 0, PX_SCA, (currentLightMode == LIGHT_HIGH) ? CRGB::White : CRGB::Black);
  fillSegment(leds_SEL, 0, PX_SEL, isBraking ? colorRed100 : CRGB::Black);

  // Clignotants prioritaires (cadence 650 ms)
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

  int sysStartIdx = PX_HC_R;
  int sysLastIdx = TOTAL_HCR_SYS - 1;
  int speedBarCount = PX_SYS - 1;

  if (speedBarCount > 0) {
    float clampedSpeed = constrain(currentSpeedKmh, 0.0f, MAX_SPEED_KMH);
    int litPixels = map((int)(clampedSpeed * 10), 0, (int)(MAX_SPEED_KMH * 10), 0, speedBarCount);
    uint8_t brightness = (currentLightMode != LIGHT_OFF) ? (SYS_MAX_BRIGHT / 2) : SYS_MAX_BRIGHT;

    for (int i = 0; i < speedBarCount; i++) {
      if (i < litPixels) {
        uint8_t hue = map(i, 0, speedBarCount, 160, 0);
        leds_HCR_SYS[sysStartIdx + i] = CHSV(hue, 255, brightness);
      } else {
        leds_HCR_SYS[sysStartIdx + i] = CRGB::Black;
      }
    }
  }

  if (currentLightMode == LIGHT_OFF) leds_HCR_SYS[sysLastIdx] = CRGB::Black;
  else if (currentLightMode == LIGHT_LOW) leds_HCR_SYS[sysLastIdx] = CRGB(0, 255, 0).nscale8(128);
  else if (currentLightMode == LIGHT_HIGH) leds_HCR_SYS[sysLastIdx] = CRGB(0, 0, 255).nscale8(128);

  FastLED.show();
}

void updateSensorsAndTelemetry() {
  isBraking = readBrakeSwitch();
  if (isBraking != lastBrakeState) {
    lastBrakeState = isBraking;
    if (currentLightMode != LIGHT_INHIBIT) {
      sendRawFrame(isBraking ? "break:true" : "break:false");
    }
  }

  if (newWheelPulse) {
    newWheelPulse = false;
    if (wheelDeltaMicros > 0) {
      float speedMs = WHEEL_CIRC_M / (wheelDeltaMicros / 1000000.0f);
      currentSpeedKmh = speedMs * 3.6f;
    }
    totalDistanceKm = (totalWheelRevs * WHEEL_CIRC_M) / 1000.0f;
  }

  if ((micros() - lastWheelPulseMicros) > 2500000) {
    currentSpeedKmh = 0.0f;
  }

  if (millis() - lastTelemetryFast >= 2000) {
    lastTelemetryFast = millis();
    sendRawFrame("speed:" + String(currentSpeedKmh, 1));
    sendRawFrame("distance:" + String(totalDistanceKm, 2));
  }
}

// =========================================================================
// 10. SETUP & LOOP
// =========================================================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_HP_M, OUTPUT);
  pinMode(PIN_HP_C, OUTPUT);
  pinMode(PIN_EXT_12, OUTPUT);

  ledcAttach(PIN_BUZ, BUZ_FREQ_CONFIRM, BUZ_PWM_RES_BITS);
  stopPassiveBuzzer();

  pinMode(PIN_SW_BRK, INPUT);
  pinMode(PIN_SW_VIB, INPUT);
  pinMode(PIN_SW_WHL, INPUT);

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

  initNimBLE();
}

void loop() {
  pollInputs();
  updatePassiveBuzzer();
  updateSensorsAndTelemetry();
  updateAllOutputs();
}