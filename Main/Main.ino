#include <Arduino.h>
#include <FastLED.h>
#include <NimBLEDevice.h>

// =========================================================================
// 1. CONFIGURATION MATÉRIELLE : SEGMENTS (7 px guidon / 18 px fourche)
// =========================================================================
#define PX_GD_L         7   // Guidon Gauche (centre > extérieur) : index 0..6
#define PX_FA_L         18  // Fourche AV Gauche (haut > bas)     : index 7..24
#define PX_GD_R         7   // Guidon Droit (extérieur > centre)  : index 0..6
#define PX_FA_R         18  // Fourche AV Droite (haut > bas)     : index 7..24

#define PX_HC_L         7   // Haut Cadre Gauche (haut > bas)
#define PX_HC_R         7   // Haut Cadre Droit (haut > bas)      : index 0..6
#define PX_SYS          6   // Témoin Système (guidon > selle)    : index 7..12

#define PX_SCA          4   // Sous Cadre Avant Sol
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
// 2. BROCHAGE HARDWARE (GPIO)
// =========================================================================
#define PIN_RMT_AV_L    13  // LIGNE-AV-L (GD-L + FA-L)
#define PIN_RMT_AV_R    14  // LIGNE-AV-R (GD-D + FA-D)
#define PIN_RMT_HC_L    22  // HC-L
#define PIN_RMT_HCR_SYS 25  // HCR-SYS (HC-R + SYS)
#define PIN_RMT_SCA     4   // SCA (Sous Cadre Avant Sol)
#define PIN_RMT_SEL     2   // SEL (Sous Selle Gabarit)
#define PIN_RMT_AR_L    32  // LIGNE-AR-L
#define PIN_RMT_AR_R    33  // LIGNE-AR-R

#define PIN_HP_M        18  // Phare principal guidon
#define PIN_HP_C        19  // Feu de code guidon/fourche
#define PIN_EXT_12      27  // Sortie auxiliaire / sirène (uniquement sur commande S:ARM_ON/OFF)
#define PIN_BUZ         21  // Buzzer passif (jamais utilisé en mode musical)

#define PIN_SW_BRK      39  // Capteur Frein Reed NO (GPIO 39 / VN)
#define PIN_SW_WHL      35  // Capteur Roue RPM Reed NO
#define PIN_SW_VIB      34  // Capteur passif Vibration Billes

// =========================================================================
// 3. CONSTANTES, LEDS & UUIDs NIMBLE (100 % BLE)
// =========================================================================
#define LED_TYPE          WS2815
#define COLOR_ORDER       RGB
#define WHEEL_CIRC_M      2.196f    // Roue 27.5"
#define MAX_SPEED_KMH     40.0f
#define MIN_VALID_SPEED_KMH 2.0f    // Sous 2 km/h -> 0.0 km/h
#define MAX_PLAUSIBLE_SPEED_KMH 65.0f
#define WHEEL_DEBOUNCE_US 90000UL   // Anti-rebond ISR roue (90 ms)
#define SYS_MAX_BRIGHT    128       // Luminosité max SYS (50%)
#define BLE_DEVICE_NAME   "Bikonect_Bike"

// Frein Reed NO : 1 = actif HIGH, 0 = actif LOW
#define BRAKE_ACTIVE_HIGH 1

const unsigned long BLINK_PERIOD_MS     = 650;
const unsigned long ECO_RAMP_MS         = 1800;
const unsigned long SCA_FADEOUT_MS      = 3500;
const float TRON_DISTANCE_M             = 1.50f;
const unsigned long BRAKE_DEBOUNCE_MS   = 35;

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

NimBLEServer* pServer = nullptr;
NimBLECharacteristic* pTxChar = nullptr;
NimBLECharacteristic* pRxChar = nullptr;
volatile bool bleConnected = false;

// =========================================================================
// 4. ÉTATS GLOBAUX DU SYSTÈME
// =========================================================================
enum OperatingMode {
  MODE_NORMAL,
  MODE_PRESET1,       // Cyberpunk (Vert / Violet)
  MODE_PRESET2,       // Tron avec couleur globale (C:COL:), SYS éteint
  MODE_PRESET3,       // Noël (Vert terne 10% + vibrations + vitesse)
  MODE_PRESET4,       // Stroboscope extrême multicolore/corrompu, SYS éteint
  MODE_LAUNCH_CONTROL,// Launch Control (C:LC)
  MODE_MUSIC1,        // Musical 1 : Shockwave & Spectre Spatial
  MODE_MUSIC2,        // Musical 2 : Stéréo Ping-Pong & Equalizer
  MODE_MUSIC3         // Musical 3 : Hyper-Flux Prismatique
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

// Verrouillage explicite via commandes BLE / USB (déverrouillé au démarrage)
bool bikeLocked = false;

// Couleur globale & luminosité globale
uint8_t customBrightness = 255;
CRGB customColor = CRGB(255, 0, 0);
bool useCustomColor = false;
bool fullBikeColorActive = false;

// États bandes musicales (M:A/M:a basses, M:B/M:b médiums, M:C/M:c aigus)
struct MusicBandState {
  uint8_t level;
  unsigned long lastHitMs;
  unsigned long lastDecayMs;
  bool strongHit;
  uint8_t stereoSide;
};

MusicBandState bassBand   = {0, 0, 0, false, 0};
MusicBandState midBand    = {0, 0, 0, false, 0};
MusicBandState trebleBand = {0, 0, 0, false, 0};
uint16_t musicSparkSeed = 1337;

// Frein
bool rawBrakeReading = false;
bool lastRawBrakeReading = false;
unsigned long lastBrakeDebounceMs = 0;
bool isBraking = false;
bool lastBrakeState = false;

// Clignotants & arrêt auto adaptatif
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
unsigned long lastRollActiveMs = 0;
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

// Télémétrie & Horloge
unsigned long lastTelemetryFast = 0;
unsigned long lastClockTimestamp = 0;

// Buffers de réception (protégés par mutex)
String bleStreamBuffer = "";
portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;
String usbBuffer = "";
String bleLineAccumulator = "";

// =========================================================================
// 5. INTERRUPTION CAPTEUR ROUE (ISR) AVEC ANTI-REBOND 90 ms
// =========================================================================
void IRAM_ATTR onWheelPulse() {
  unsigned long now = micros();
  if (lastWheelPulseMicros == 0) {
    lastWheelPulseMicros = now;
    totalWheelRevs++;
    return;
  }
  unsigned long delta = now - lastWheelPulseMicros;
  if (delta >= WHEEL_DEBOUNCE_US) {
    wheelDeltaMicros = delta;
    lastWheelPulseMicros = now;
    totalWheelRevs++;
    newWheelPulse = true;
  }
}

// =========================================================================
// 6. ÉMISSION SYSTÉMATIQUE AVEC '\n' (USB + NIMBLE TX NOTIFY)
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

// =========================================================================
// 8. GESTION MODES, MUSIQUE & EXTINCTION PROPRE
// =========================================================================
bool isMusicMode(OperatingMode m) {
  return (m == MODE_MUSIC1 || m == MODE_MUSIC2 || m == MODE_MUSIC3);
}

void resetMusicBands() {
  unsigned long now = millis();
  bassBand   = {0, 0, now, false, 0};
  midBand    = {0, 0, now, false, 0};
  trebleBand = {0, 0, now, false, 0};
}

void clearAllStripsAndHeadlights() {
  digitalWrite(PIN_HP_M, LOW);
  digitalWrite(PIN_HP_C, LOW);
  FastLED.clear();
  FastLED.show();
}

void setMode(OperatingMode nextMode, const char* ackFrame) {
  if (currentOpMode != nextMode) {
    clearAllStripsAndHeadlights();
    if (isMusicMode(currentOpMode) || isMusicMode(nextMode)) {
      resetMusicBands();
    }
    currentOpMode = nextMode;
    if (nextMode != MODE_NORMAL) {
      fullBikeColorActive = false;
    }
    if (nextMode != MODE_LAUNCH_CONTROL) {
      lcShowingResult = false;
    }
    if (nextMode == MODE_PRESET2) {
      tronCycleStartMs = millis();
    } else if (nextMode == MODE_PRESET3) {
      lastXmasAnimMs = millis();
    } else if (nextMode == MODE_LAUNCH_CONTROL) {
      lcState = LC_SELECT_TARGET;
      lcTargetSpeedKmh = 40;
      lcEnterMs = millis();
      lcShowingResult = false;
    }
  }
  if (ackFrame != nullptr && ackFrame[0] != '\0') {
    sendFrame(String(ackFrame));
  }
}

void setBikeLocked(bool locked) {
  if (bikeLocked != locked) {
    bikeLocked = locked;
    clearAllStripsAndHeadlights();
    if (bikeLocked) {
      currentBlinker = BLINK_NONE;
      fullBikeColorActive = false;
      resetMusicBands();
    }
  }
  sendFrame(bikeLocked ? "lock:true" : "lock:false");
}

void registerMusicHit(char token, unsigned long nowMs) {
  if (token == 'A' || token == 'a') {
    bassBand.level = (token == 'A') ? 255 : 165;
    bassBand.strongHit = (token == 'A');
    bassBand.lastHitMs = nowMs;
    bassBand.lastDecayMs = nowMs;
  } else if (token == 'B' || token == 'b') {
    midBand.level = (token == 'B') ? 255 : 165;
    midBand.strongHit = (token == 'B');
    midBand.lastHitMs = nowMs;
    midBand.lastDecayMs = nowMs;
    midBand.stereoSide = (midBand.stereoSide == 0) ? 1 : 0;
  } else if (token == 'C' || token == 'c') {
    trebleBand.level = (token == 'C') ? 255 : 165;
    trebleBand.strongHit = (token == 'C');
    trebleBand.lastHitMs = nowMs;
    trebleBand.lastDecayMs = nowMs;
    musicSparkSeed = (uint16_t)(musicSparkSeed * 1664525UL + 1013904223UL);
  }
}

void updateMusicDecay(unsigned long nowMs) {
  auto decayOne = [&](MusicBandState& b, uint8_t stepPerTick, unsigned long tickMs) {
    if (b.level > 0 && (nowMs - b.lastDecayMs) >= tickMs) {
      b.lastDecayMs = nowMs;
      b.level = (b.level > stepPerTick) ? (uint8_t)(b.level - stepPerTick) : 0;
      if (b.level < 35) b.strongHit = false;
    }
  };
  // Décroissance fluide pour laisser les impulsions bien visibles tout en revenant au noir au silence
  decayOne(bassBand, 7, 25);
  decayOne(midBand, 7, 25);
  decayOne(trebleBand, 9, 22);
}

void spawnChristmasDots(unsigned long nowMs) {
  struct StripInfo { uint8_t id; uint16_t len; };
  StripInfo strips[] = {
    {0, TOTAL_AV_L}, {1, TOTAL_AV_R}, {2, TOTAL_HC_L},
    {3, PX_HC_R},    {4, TOTAL_SCA},  {5, TOTAL_SEL},
    {6, TOTAL_AR_L}, {7, TOTAL_AR_R}
  };

  CRGB dotColor = CHSV(random8(), 255, 255);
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

// =========================================================================
// 9. PARSING DES COMMANDES (DÉLIMITÉES PAR '\n')
// =========================================================================
void processCommand(String cmd) {
  cmd.replace("\r", "");
  cmd.trim();
  if (cmd.length() == 0) return;
  logDebug("RX_CMD", cmd);

  unsigned long now = millis();

  // --- Sécurité / Verrouillage explicite (S:) ---
  if (cmd == "S:LOCK") {
    setBikeLocked(true);
    return;
  }
  else if (cmd == "S:UNLOCK") {
    setBikeLocked(false);
    return;
  }
  else if (cmd == "S:TOGLOCK") {
    setBikeLocked(!bikeLocked);
    return;
  }
  else if (cmd == "S:ARM_ON") {
    if (!bikeLocked && currentLightMode != LIGHT_INHIBIT) {
      digitalWrite(PIN_EXT_12, HIGH);
      sendFrame("arm:true");
    }
    return;
  }
  else if (cmd == "S:ARM_OFF") {
    digitalWrite(PIN_EXT_12, LOW);
    sendFrame("arm:false");
    return;
  }

  // --- Lumière (L:) ---
  if (cmd == "L:OFF") {
    currentLightMode = LIGHT_OFF;
    fullBikeColorActive = false;
    sendFrame("light:false");
  }
  else if (cmd == "L:LOW") {
    currentLightMode = LIGHT_LOW;
    fullBikeColorActive = false;
    sendFrame("light:true");
  }
  else if (cmd == "L:HIGH") {
    currentLightMode = LIGHT_HIGH;
    fullBikeColorActive = false;
    sendFrame("light:true");
  }
  else if (cmd == "L:INHIBIT") {
    currentLightMode = LIGHT_INHIBIT;
    currentBlinker = BLINK_NONE;
    fullBikeColorActive = false;
    digitalWrite(PIN_EXT_12, LOW);
    clearAllStripsAndHeadlights();
    sendFrame("light:false");
  }
  else if (cmd == "L:LEFT") {
    if (!bikeLocked && currentLightMode != LIGHT_INHIBIT) {
      currentBlinker = BLINK_LEFT;
      lastBlinkCycle = now;
      blinkMinSpeedKmh = currentSpeedKmh;
      sendFrame("bl:l");
    }
  }
  else if (cmd == "L:RIGHT") {
    if (!bikeLocked && currentLightMode != LIGHT_INHIBIT) {
      currentBlinker = BLINK_RIGHT;
      lastBlinkCycle = now;
      blinkMinSpeedKmh = currentSpeedKmh;
      sendFrame("bl:r");
    }
  }
  else if (cmd == "L:STOP") {
    currentBlinker = BLINK_NONE;
    sendFrame("bl:false");
  }

  // --- Couleur globale & luminosité globale (C:COL: / C:BRI:) ---
  else if (cmd.startsWith("C:COL:")) {
    String hexStr = cmd.substring(6);
    hexStr.trim();
    if (hexStr.startsWith("#")) hexStr.remove(0, 1);
    if (hexStr.length() == 6) {
      long hexVal = strtol(hexStr.c_str(), nullptr, 16);
      customColor = CRGB((hexVal >> 16) & 0xFF, (hexVal >> 8) & 0xFF, hexVal & 0xFF);
      useCustomColor = true;
      if (!bikeLocked && currentLightMode != LIGHT_INHIBIT) {
        currentOpMode = MODE_NORMAL;
        fullBikeColorActive = true;
      }
      sendFrame("color:" + hexStr);
    }
  }
  else if (cmd.startsWith("C:BRI:")) {
    int bri = cmd.substring(6).toInt();
    customBrightness = (uint8_t)constrain(bri, 0, 255);
    sendFrame("bri:" + String(customBrightness));
  }

  // --- Presets & Mode Normal (C:) ---
  else if (cmd == "C:N") {
    fullBikeColorActive = false;
    setMode(MODE_NORMAL, "mode:normal");
  }
  else if (cmd == "C:P1") {
    setMode(MODE_PRESET1, "preset:1");
  }
  else if (cmd == "C:P2") {
    setMode(MODE_PRESET2, "preset:2");
  }
  else if (cmd == "C:P3") {
    setMode(MODE_PRESET3, "preset:3");
  }
  else if (cmd == "C:P4") {
    setMode(MODE_PRESET4, "preset:4");
  }
  else if (cmd == "C:LC") {
    if (!bikeLocked && currentLightMode != LIGHT_INHIBIT) {
      setMode(MODE_LAUNCH_CONTROL, "mode:lc");
    }
  }

  // --- Modes Musicaux & Impulsions avec préfixe M: (et tolérance sans M:) ---
  else if (cmd == "M:1" || cmd == "1") {
    setMode(MODE_MUSIC1, "music:1");
  }
  else if (cmd == "M:2" || cmd == "2") {
    setMode(MODE_MUSIC2, "music:2");
  }
  else if (cmd == "M:3" || cmd == "3") {
    setMode(MODE_MUSIC3, "music:3");
  }
  else if (cmd.startsWith("M:") || cmd.startsWith("m:")) {
    String payload = cmd.substring(2);
    payload.trim();
    for (unsigned int i = 0; i < payload.length(); i++) {
      char ch = payload.charAt(i);
      if (ch == 'A' || ch == 'a' || ch == 'B' || ch == 'b' || ch == 'C' || ch == 'c') {
        registerMusicHit(ch, now);
      } else if (ch == '1') {
        setMode(MODE_MUSIC1, "music:1");
      } else if (ch == '2') {
        setMode(MODE_MUSIC2, "music:2");
      } else if (ch == '3') {
        setMode(MODE_MUSIC3, "music:3");
      }
    }
  }
  else if (cmd == "A" || cmd == "a" || cmd == "B" || cmd == "b" || cmd == "C" || cmd == "c") {
    registerMusicHit(cmd.charAt(0), now);
  }

  // --- Horloge (Clo:timestamp) ---
  else if (cmd.startsWith("Clo:")) {
    lastClockTimestamp = (unsigned long)strtoul(cmd.substring(4).c_str(), nullptr, 10);
    logDebug("CLOCK", "Timestamp reçu : " + String(lastClockTimestamp));
  }
}

void pollInputs() {
  // USB : découpage strict ligne par ligne sur '\n'
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      processCommand(usbBuffer);
      usbBuffer = "";
    } else if (c != '\r') {
      usbBuffer += c;
    }
  }

  // NimBLE : extraction protégée par portMUX et découpage strict sur '\n'
  String pendingBle = "";
  portENTER_CRITICAL(&bleMux);
  pendingBle = bleStreamBuffer;
  bleStreamBuffer = "";
  portEXIT_CRITICAL(&bleMux);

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
// 10. CAPTEURS, AUTOMATISMES & TÉLÉMÉTRIE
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
  unsigned long nowUs = micros();

  // 1. Frein avec anti-rebond 35 ms (sans appel d'urgence)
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

  // Launch Control : maintien >= 1000 ms
  if (currentOpMode == MODE_LAUNCH_CONTROL && isBraking) {
    unsigned long heldMs = now - lcBrakePressStartMs;
    if (lcState == LC_SELECT_TARGET && heldMs >= 1000) {
      lcState = LC_VALIDATING_HOLD;
      sendFrame("lc_state:validated");
    } else if (lcState == LC_PREP_READY && heldMs >= 35) {
      lcState = LC_SECOND_HOLD;
    }
  }

  // 2. Vibrations (SW-VIB) pour Preset 3 (Noël)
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
    if (currentOpMode == MODE_PRESET3 && !bikeLocked && currentLightMode != LIGHT_INHIBIT && changesLastSec < 2) {
      spawnChristmasDots(now);
    }
  }

  // 3. Impulsions roue (SW-WHL) : seuil < 2.0 km/h forcé à 0.0 km/h + rejet pics aberrants
  if (newWheelPulse) {
    newWheelPulse = false;
    unsigned long deltaUs = wheelDeltaMicros;
    if (deltaUs > 0) {
      float speedMs = WHEEL_CIRC_M / (deltaUs / 1000000.0f);
      float rawSpeedKmh = speedMs * 3.6f;

      if (rawSpeedKmh < MIN_VALID_SPEED_KMH) {
        currentSpeedKmh = 0.0f;
      } else if (rawSpeedKmh <= MAX_PLAUSIBLE_SPEED_KMH) {
        currentSpeedKmh = rawSpeedKmh;
        if (speedMs > 0.05f) {
          unsigned long computedMs = (unsigned long)((TRON_DISTANCE_M / speedMs) * 1000.0f);
          tronTransitMs = constrain(computedMs, 150UL, 8000UL);
        }
      }
    }
    totalDistanceKm = (totalWheelRevs * WHEEL_CIRC_M) / 1000.0f;

    if (currentSpeedKmh >= MIN_VALID_SPEED_KMH) {
      lastRollActiveMs = now;
      if (!isRolling) {
        isRolling = true;
        hasEverRolled = true;
        rollStateChangedMs = now;
      }
    } else if (isRolling) {
      isRolling = false;
      rollStateChangedMs = now;
    }
  }

  // Si plus d'impulsion depuis > 3,95 s (seuil 2 km/h) -> vitesse à 0.0 km/h
  if (lastWheelPulseMicros == 0 || (nowUs - lastWheelPulseMicros) > 3953000UL) {
    currentSpeedKmh = 0.0f;
    if (isRolling) {
      isRolling = false;
      rollStateChangedMs = now;
    }
  }

  // 4. Économie d'énergie (50% à l'arrêt / avant 1er roulage -> rampe ~1,8 s vers 100% en roulage)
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

  // 5. Éclairage sol SCA (blanc à l'arrêt en L:OFF et L:HIGH, fade-out ~3,5 s au roulage, éteint en L:LOW / L:INHIBIT)
  if (currentLightMode == LIGHT_INHIBIT || currentLightMode == LIGHT_LOW) {
    scaFadeFactor = 0.0f;
  } else if (currentLightMode == LIGHT_HIGH) {
    scaFadeFactor = 1.0f;
  } else {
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

  // 7. Machine à états vitesse du Launch Control (C:LC)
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
        setMode(MODE_NORMAL, "mode:normal");
      }
    }
  }

  // 8. Télémétrie périodique en arrière-plan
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
// 11. HELPERS DE RENDU PAR SEGMENT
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

void clearSysOnly() {
  int sysStartIdx = PX_HC_R;
  for (int i = 0; i < PX_SYS; i++) {
    leds_HCR_SYS[sysStartIdx + i] = CRGB::Black;
  }
}

void renderSysGauge(bool dimGreenMode) {
  int sysStartIdx = PX_HC_R;
  int sysLastIdx = TOTAL_HCR_SYS - 1;
  int speedBarCount = PX_SYS - 1;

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

  if (currentOpMode == MODE_NORMAL || isMusicMode(currentOpMode)) {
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
  if (currentLightMode == LIGHT_INHIBIT || bikeLocked) {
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

// =========================================================================
// 12. RENDU MODE NORMAL, PRESETS 1..4 & LAUNCH CONTROL
// =========================================================================
void renderNormalMode() {
  if (fullBikeColorActive && useCustomColor) {
    fill_solid(leds_AV_L, TOTAL_AV_L, customColor);
    fill_solid(leds_AV_R, TOTAL_AV_R, customColor);
    fill_solid(leds_HC_L, TOTAL_HC_L, customColor);
    fill_solid(leds_HCR_SYS, TOTAL_HCR_SYS, customColor);
    fill_solid(leds_SCA, TOTAL_SCA, customColor);
    fill_solid(leds_SEL, TOTAL_SEL, customColor);
    fill_solid(leds_AR_L, TOTAL_AR_L, customColor);
    fill_solid(leds_AR_R, TOTAL_AR_R, customColor);
    return;
  }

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

  renderSysGauge(false);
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

  renderSysGauge(false);
}

void renderPreset2Tron() {
  FastLED.clear();
  clearSysOnly();

  // Couleur de la traînée pilotée par la couleur globale (C:COL:), rouge par défaut
  CRGB trailBase = useCustomColor ? customColor : CRGB(255, 0, 0);

  const int TOTAL_PATH = PX_FA_L + PX_GD_L + PX_HC_L + PX_SCA + PX_AR_L;
  unsigned long elapsed = millis() - tronCycleStartMs;
  if (tronTransitMs == 0) tronTransitMs = 2000;
  float progress = (float)(elapsed % tronTransitMs) / (float)tronTransitMs;
  int headPos = (int)(progress * (TOTAL_PATH + 10));

  for (int offset = 0; offset < 10; offset++) {
    int idx = headPos - offset;
    if (idx < 0 || idx >= TOTAL_PATH) continue;

    uint8_t scaleVal = (offset < 4) ? 255 : (uint8_t)map(offset, 4, 9, 210, 15);
    CRGB c = trailBase;
    c.nscale8(scaleVal);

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

  fillSegment(leds_SEL, 0, PX_SEL, isBraking ? trailBase : CRGB::Black);
  // SYS reste strictement éteint en mode Tron
  clearSysOnly();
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
  if (currentSpeedKmh >= MIN_VALID_SPEED_KMH) {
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

  renderSysGauge(true);
}

void renderPreset4StrobeExtreme() {
  // Fréquences extrêmes (~40-80 Hz), toutes couleurs, effet corrompu/glitch, SYS éteint
  uint32_t tUs = micros();
  uint32_t phase = tUs / 12000UL; // ~83 Hz de tick brut

  auto glitchFill = [&](CRGB* strip, int len, uint32_t seedSalt) {
    for (int i = 0; i < len; i++) {
      uint32_t h = (phase * 2654435761UL) ^ ((uint32_t)(i + 1) * 2246822519UL) ^ (seedSalt * 3266489917UL);
      h ^= (h >> 13);
      h *= 1274126177UL;
      h ^= (h >> 16);

      if ((h & 0x7U) == 0U) {
        strip[i] = CRGB::Black; // coupures "corrompues" franches
      } else {
        uint8_t hue = (uint8_t)(h & 0xFFU);
        uint8_t val = ((h >> 8) & 0x1U) ? 255 : 180;
        strip[i] = CHSV(hue, 255, val);
      }
    }
  };

  glitchFill(leds_AV_L, TOTAL_AV_L, 1);
  glitchFill(leds_AV_R, TOTAL_AV_R, 2);
  glitchFill(leds_HC_L, TOTAL_HC_L, 3);
  glitchFill(leds_HCR_SYS, PX_HC_R, 4);
  glitchFill(leds_SCA, TOTAL_SCA, 5);
  glitchFill(leds_SEL, TOTAL_SEL, 6);
  glitchFill(leds_AR_L, TOTAL_AR_L, 7);
  glitchFill(leds_AR_R, TOTAL_AR_R, 8);

  // Phares en stroboscope chaotique haute fréquence
  uint32_t hpSlot = (tUs / 14000UL) % 7UL;
  digitalWrite(PIN_HP_M, (hpSlot == 0UL || hpSlot == 2UL || hpSlot == 5UL) ? HIGH : LOW);
  digitalWrite(PIN_HP_C, (hpSlot == 1UL || hpSlot == 2UL || hpSlot == 4UL) ? HIGH : LOW);

  // SYS reste strictement éteint
  clearSysOnly();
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

// =========================================================================
// 13. RENDU DES 3 MODES MUSICAUX (1, 2, 3) — REPOS EN NOIR / ÉTEINT
// =========================================================================
void applyMusicOverlays(unsigned long nowMs) {
  FastLED.clear();
  digitalWrite(PIN_HP_M, LOW);
  digitalWrite(PIN_HP_C, LOW);

  if (currentOpMode == MODE_MUSIC1) {
    if (bassBand.level > 0) {
      uint8_t lvl = bassBand.level;
      int wavePos = (int)(((nowMs - bassBand.lastHitMs) % 360) * (PX_AR_L + PX_FA_L) / 360UL);
      CRGB shockCol = CRGB(lvl, 0, (uint8_t)(lvl / 2));

      for (int i = 0; i < PX_FA_L; i++) {
        uint8_t d = (uint8_t)max(0, 255 - abs(i - wavePos) * 36);
        CRGB c = shockCol.nscale8(d);
        leds_AV_L[PX_GD_L + i] = c;
        leds_AV_R[PX_GD_R + i] = c;
      }
      for (int i = 0; i < PX_AR_L; i++) {
        uint8_t d = (uint8_t)max(0, 255 - abs(i - wavePos) * 28);
        CRGB c = shockCol.nscale8(d);
        leds_AR_L[i] = c;
        leds_AR_R[i] = c;
      }
      if (bassBand.strongHit && (nowMs - bassBand.lastHitMs) < 120) {
        digitalWrite(PIN_HP_C, HIGH);
        fillSegment(leds_SCA, 0, PX_SCA, CRGB(lvl, 0, (uint8_t)(lvl / 2)));
      } else if (lvl > 30) {
        fillSegment(leds_SCA, 0, PX_SCA, CRGB((uint8_t)(lvl / 2), 0, (uint8_t)(lvl / 4)));
      }
    }

    if (midBand.level > 0) {
      uint8_t lvl = midBand.level;
      int span = map(lvl, 0, 255, 1, PX_GD_L);
      CRGB midCol = CRGB(0, (uint8_t)(lvl / 2), lvl);
      for (int i = 0; i < span; i++) {
        leds_AV_L[i] = midCol;
        setRightHandlebarPixel(i, midCol);
      }
      int rearSpan = map(lvl, 0, 255, 2, PX_AR_L / 2);
      for (int i = 0; i < rearSpan; i++) {
        leds_AR_L[i] += midCol;
        leds_AR_R[i] += midCol;
      }
    }

    if (trebleBand.level > 0) {
      uint8_t lvl = trebleBand.level;
      CRGB spkCol = CRGB(lvl, lvl, (uint8_t)(lvl / 2));
      uint16_t s = musicSparkSeed;
      for (int i = 0; i < PX_HC_L; i++) {
        if (((s >> (i % 15)) & 1U) != 0) leds_HC_L[i] += spkCol;
        if (((s >> ((i + 3) % 15)) & 1U) != 0) leds_HCR_SYS[i] += spkCol;
      }
      leds_AV_L[PX_GD_L - 1] += spkCol;
      setRightHandlebarPixel(PX_GD_R - 1, spkCol);
    }
  }
  else if (currentOpMode == MODE_MUSIC2) {
    if (bassBand.level > 0) {
      uint8_t lvl = bassBand.level;
      int rise = map(lvl, 0, 255, 1, PX_FA_L);
      CRGB bassCol = CRGB(lvl, (uint8_t)(lvl * 0.43f), 0);
      for (int i = 0; i < rise; i++) {
        int upFork = (PX_FA_L - 1) - i;
        leds_AV_L[PX_GD_L + upFork] = bassCol;
        leds_AV_R[PX_GD_R + upFork] = bassCol;
        if (i < PX_AR_L) {
          leds_AR_L[(PX_AR_L - 1) - i] = bassCol;
          leds_AR_R[(PX_AR_R - 1) - i] = bassCol;
        }
      }
      if (bassBand.strongHit && (nowMs - bassBand.lastHitMs) < 110) {
        digitalWrite(PIN_HP_C, HIGH);
      }
    }

    if (midBand.level > 0) {
      uint8_t lvl = midBand.level;
      CRGB pingCol = CRGB(0, lvl, (uint8_t)(lvl * 0.7f));
      if (midBand.stereoSide == 0) {
        fillSegment(leds_AV_L, 0, TOTAL_AV_L, pingCol);
        fillSegment(leds_HC_L, 0, PX_HC_L, pingCol);
        fillSegment(leds_AR_L, 0, PX_AR_L, pingCol);
      } else {
        fillSegment(leds_AV_R, 0, TOTAL_AV_R, pingCol);
        fillSegment(leds_HCR_SYS, 0, PX_HC_R, pingCol);
        fillSegment(leds_AR_R, 0, PX_AR_R, pingCol);
      }
    }

    if (trebleBand.level > 0) {
      uint8_t lvl = trebleBand.level;
      int reach = map(lvl, 0, 255, 1, PX_GD_L);
      CRGB boltCol = CRGB(lvl, 0, lvl);
      for (int i = 0; i < reach; i++) {
        leds_AV_L[i] += boltCol;
        setRightHandlebarPixel(i, boltCol);
      }
      if (!isBraking) {
        fillSegment(leds_SEL, 0, PX_SEL, boltCol.nscale8(180));
      }
    }
  }
  else if (currentOpMode == MODE_MUSIC3) {
    if (bassBand.level > 0) {
      uint8_t lvl = bassBand.level;
      uint8_t hue = (uint8_t)((nowMs / 4) & 0xFF);
      int pos = (int)(((nowMs - bassBand.lastHitMs) % 320) * (PX_AR_L + PX_FA_L) / 320UL);
      for (int tail = 0; tail < 5; tail++) {
        int idx = pos - tail;
        if (idx < 0) continue;
        uint8_t v = (uint8_t)scale8(lvl, (uint8_t)(255 - tail * 45));
        CRGB c = CHSV((uint8_t)(hue + tail * 18), 255, v);
        if (idx < PX_FA_L) {
          leds_AV_L[PX_GD_L + idx] = c;
          leds_AV_R[PX_GD_R + idx] = c;
        } else if (idx - PX_FA_L < PX_AR_L) {
          int rIdx = idx - PX_FA_L;
          leds_AR_L[rIdx] = c;
          leds_AR_R[rIdx] = c;
        }
      }
      if (bassBand.strongHit && (nowMs - bassBand.lastHitMs) < 110) {
        digitalWrite(PIN_HP_C, HIGH);
        fillSegment(leds_SCA, 0, PX_SCA, CHSV(hue, 255, lvl));
      }
    }

    if (midBand.level > 0) {
      uint8_t lvl = midBand.level;
      uint8_t baseHue = (uint8_t)((nowMs / 6) & 0xFF);
      uint8_t stepHue = midBand.strongHit ? 10 : 5;
      for (int i = 0; i < PX_AR_L; i++) {
        leds_AR_L[i] += CHSV((uint8_t)(baseHue + i * stepHue), 255, lvl);
        leds_AR_R[i] += CHSV((uint8_t)(baseHue + 128 + i * stepHue), 255, lvl);
      }
      for (int i = 0; i < PX_HC_L; i++) {
        leds_HC_L[i] += CHSV((uint8_t)(baseHue + i * 14), 255, (uint8_t)(lvl * 0.8f));
        leds_HCR_SYS[i] += CHSV((uint8_t)(baseHue + 64 + i * 14), 255, (uint8_t)(lvl * 0.8f));
      }
    }

    if (trebleBand.level > 0) {
      uint8_t lvl = trebleBand.level;
      CRGB starCol = CRGB(lvl, lvl, lvl);
      uint16_t s = musicSparkSeed;
      for (int i = 0; i < TOTAL_AV_L; i += 2) {
        if (((s + i * 37) % 7) == 0) {
          leds_AV_L[i] += starCol;
          leds_AV_R[i] += starCol;
        }
      }
      for (int i = 0; i < PX_SCA; i++) {
        if (((s + i * 19) % 3) == 0) leds_SCA[i] += starCol;
      }
    }
  }

  if (isBraking && currentLightMode != LIGHT_INHIBIT) {
    fillSegment(leds_SEL, 0, PX_SEL, CRGB(255, 0, 0));
    fillSegment(leds_AR_L, 0, PX_AR_L, CRGB(255, 0, 0));
    fillSegment(leds_AR_R, 0, PX_AR_R, CRGB(255, 0, 0));
  }

  renderSysGauge(false);
}

// =========================================================================
// 14. DISPATCH PRINCIPAL DES SORTIES (PRIORITÉS ABSOLUES)
// =========================================================================
void updateAllOutputs() {
  unsigned long now = millis();
  updateMusicDecay(now);

  // Priorité 1 : L:INHIBIT ou vélo verrouillé (S:LOCK)
  if (currentLightMode == LIGHT_INHIBIT || bikeLocked) {
    digitalWrite(PIN_HP_M, LOW);
    digitalWrite(PIN_HP_C, LOW);
    FastLED.setBrightness(255);
    FastLED.clear();
    FastLED.show();
    return;
  }

  if (isMusicMode(currentOpMode)) {
    FastLED.setBrightness(255);
    applyMusicOverlays(now);
    FastLED.show();
    return;
  }

  if (currentOpMode == MODE_PRESET4) {
    FastLED.setBrightness(255);
    renderPreset4StrobeExtreme();
    FastLED.show();
    return;
  }

  updateHeadlightsHardware();

  float ecoMult = fullBikeColorActive ? 1.0f : ecoBrightnessFactor;
  float baseBri = (float)customBrightness * ecoMult;
  uint8_t finalBri = (uint8_t)constrain((int)baseBri, 10, 255);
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
    case MODE_LAUNCH_CONTROL:
      renderLaunchControl();
      break;
    default:
      renderNormalMode();
      break;
  }

  FastLED.show();
}

// =========================================================================
// 15. SETUP & LOOP
// =========================================================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_HP_M, OUTPUT);
  pinMode(PIN_HP_C, OUTPUT);
  pinMode(PIN_EXT_12, OUTPUT);
  pinMode(PIN_BUZ, OUTPUT);

  digitalWrite(PIN_HP_M, LOW);
  digitalWrite(PIN_HP_C, LOW);
  digitalWrite(PIN_EXT_12, LOW);
  digitalWrite(PIN_BUZ, LOW);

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

  lastRollActiveMs = millis();
  tronCycleStartMs = millis();
  resetMusicBands();

  initNimBLE();
  sendFrame("lock:false");
}

void loop() {
  pollInputs();
  updateSensorsAndTelemetry();
  updateAllOutputs();
}