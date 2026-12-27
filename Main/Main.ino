#include <Arduino.h>
#include <FastLED.h>
#include <NimBLEDevice.h>
#include <algorithm>
#include <cmath>

// =========================================================================
// 1. CONFIGURATION MATÉRIELLE : SEGMENTS (7 px guidon / 18 px fourche)
// =========================================================================
#define BIKE_LENGTH_M   1.10f   // Longueur du vélo : 1,10 m

#define PX_GD_L         7       // Guidon Gauche (centre > extérieur) : index 0..6
#define PX_FA_L         18      // Fourche AV Gauche (haut > bas)     : index 7..24
#define PX_GD_R         7       // Guidon Droit (extérieur > centre)  : index 0..6
#define PX_FA_R         18      // Fourche AV Droite (haut > bas)     : index 7..24

#define PX_HC_L         7       // Haut Cadre Gauche (haut > bas)
#define PX_HC_R         7       // Haut Cadre Droit (haut > bas)      : index 0..6
#define PX_SYS          6       // Témoin Système (guidon > selle)    : index 7..12

#define PX_SCA          4       // Sous Cadre Avant Sol
#define PX_SEL          10      // Sous Selle (gauche > droite)

#define PX_AR_L         29      // Descente montant arrière gauche (haut > bas)
#define PX_AR_R         29      // Descente montant arrière droit (haut > bas)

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
// 2. BROCHAGE HARDWARE (GPIO) & PWM (ESP32 CORE v3.x)
// =========================================================================
#define PIN_RMT_AV_L    13      // LIGNE-AV-L (GD-L + FA-L)
#define PIN_RMT_AV_R    14      // LIGNE-AV-R (GD-D + FA-D)
#define PIN_RMT_HC_L    22      // HC-L
#define PIN_RMT_HCR_SYS 25      // HCR-SYS (HC-R + SYS)
#define PIN_RMT_SCA     4       // SCA (Sous Cadre Avant Sol)
#define PIN_RMT_SEL     2       // SEL (Sous Selle Gabarit)
#define PIN_RMT_AR_L    32      // LIGNE-AR-L
#define PIN_RMT_AR_R    33      // LIGNE-AR-R

#define PIN_HP_M        18      // Phare principal guidon 12 V (PWM MOSFET)
#define PIN_HP_C        19      // Feu de code guidon/fourche 12 V (PWM MOSFET)
#define PIN_EXT_12      27      // Sirène 12 V active (TOUT-OU-RIEN, jamais PWM)
#define PIN_BUZ         21      // Buzzer passif (PWM modulation de fréquence)

#define PIN_SW_BRK      39      // Capteur Frein Reed NO (GPIO 39 / VN)
#define PIN_SW_WHL      35      // Capteur Roue RPM Reed NO
#define PIN_SW_VIB      34      // Capteur passif Vibration Billes

#define HP_PWM_FREQ_HZ    20000
#define HP_PWM_RES_BITS   8
#define BUZ_PWM_RES_BITS  8

// =========================================================================
// 3. CONSTANTES, LEDS & UUIDs NIMBLE
// =========================================================================
#define LED_TYPE                  WS2815
#define COLOR_ORDER               RGB
#define WHEEL_CIRC_M              2.196f    // Roue 27.5"
#define MAX_SPEED_KMH             40.0f     // Borne interne absolue compteur SYS & télémétrie
#define MIN_VALID_SPEED_KMH       2.0f      // Sous 2 km/h -> 0.0 km/h
#define MAX_PLAUSIBLE_SPEED_KMH   65.0f
#define WHEEL_DEBOUNCE_US         90000UL   // Anti-rebond ISR roue (90 ms)
#define WHEEL_STOP_TIMEOUT_US     3953000UL // Timeout arrêt (~3,95 s)
#define SYS_MAX_BRIGHT            128       // Luminosité max SYS (50%)
#define BLE_DEFAULT_NAME          "Project_Sakura-YZK #56"

#define BRAKE_ACTIVE_HIGH         1

const unsigned long BLINK_PERIOD_MS       = 650;
const unsigned long ECO_RAMP_MS           = 10000UL; // Synchronisé sur 10 s
const unsigned long SCA_FADEOUT_MS        = 10000UL; // Fondu SCA 10 s à l'arrêt
const float TRON_DISTANCE_M               = 1.50f;
const unsigned long BRAKE_DEBOUNCE_MS     = 35;

// Anti-rebond verrouillage auto sur absence de client (10 s)
const unsigned long ABSENCE_LOCK_DELAY_MS = 10000UL;

// Durées & transitions Alarme
const unsigned long ALARM_ARM_FADE_MS     = 2200UL; // Verrouillage sobre
const unsigned long ALARM_LVL1_MS         = 10000UL;
const unsigned long ALARM_LVL1_COOLDOWN   = 1000UL;
const unsigned long ALARM_LVL2_MS         = 20000UL;
const unsigned long ALARM_LVL2_COOLDOWN   = 1000UL;
const unsigned long ALARM_SIREN_HALF_MS   = 500UL;
const unsigned long ALARM_RAMP_IN_MS      = 1200UL;
const unsigned long ALARM_RAMP_OUT_MS     = 1800UL;

// Animation muette de déverrouillage
const unsigned long UNLOCK_WAVE_MS        = 1600UL;

#define SERVICE_UUID              "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_RX_UUID              "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_TX_UUID              "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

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

portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;
volatile int activeBleClients = 0;
volatile uint16_t bleNegotiatedMtu = 23;
volatile bool pendingAppUnlock = false;
volatile bool pendingAbsenceCheck = false;
unsigned long lastBleSeenMs = 0;
bool absenceTimerRunning = false;

// =========================================================================
// 4. ÉTATS GLOBAUX DU SYSTÈME
// =========================================================================
enum OperatingMode {
  MODE_NORMAL,
  MODE_PRESET1,       // Cyberpunk (Vert / Violet)
  MODE_PRESET2,       // Tron (couleur traînée dédiée, SYS éteint)
  MODE_PRESET3,       // Noël (Vert terne 10% + vibrations + vitesse)
  MODE_PRESET4,       // Stroboscope extrême multicolore/corrompu, SYS éteint
  MODE_LAUNCH_CONTROL,// Launch Control (C:LC)
  MODE_MUSIC1,        // Musical 1 : Shockwave & Spectre Spatial
  MODE_MUSIC2,        // Musical 2 : Stéréo Ping-Pong & Equalizer
  MODE_MUSIC3         // Musical 3 : Hyper-Flux Prismatique
};

enum LightMode { LIGHT_OFF, LIGHT_LOW, LIGHT_HIGH, LIGHT_INHIBIT };
enum BlinkerState { BLINK_NONE, BLINK_LEFT, BLINK_RIGHT };

enum AlarmSubState {
  ALARM_ARMING,       // Verrouillage sobre : balayage atténué + fade-out
  ALARM_STANDBY,      // Veille armée : tout éteint hors dernier pixel SYS bleu très faible
  ALARM_LEVEL1,       // Pré-alerte 10 s
  ALARM_LEVEL2        // Alerte forte 20 s + sirène active 0,5 s ON / 0,5 s OFF
};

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

// Verrouillage / Mode Alarme (déverrouillé par défaut au démarrage)
bool bikeLocked = false;
AlarmSubState alarmState = ALARM_STANDBY;
unsigned long alarmArmStartMs = 0;
unsigned long alarmLvl1StartMs = 0;
unsigned long alarmLvl2StartMs = 0;
unsigned long alarmLvl2LastRetriggerMs = 0;
unsigned long alarmLvl1BeepUntilMs = 0;
unsigned long alarmExitFadeStartMs = 0;
bool alarmExitingSmooth = false;
String alarmOriginType = "";
unsigned long alarmOriginTimestamp = 0;

// Animation muette de déverrouillage
bool unlockWaveActive = false;
unsigned long unlockWaveStartMs = 0;

// Couleur globale, couleur Tron dédiée & luminosité globale
uint8_t customBrightness = 255;
CRGB fullBikeColor = CRGB(255, 110, 0);
bool fullBikeColorActive = false;
CRGB tronColor = CRGB(255, 0, 0);

// Bandes musicales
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

// Frein & Vibrations
bool lastRawBrakeReading = false;
unsigned long lastBrakeDebounceMs = 0;
bool isBraking = false;
bool lastBrakeState = false;

int lastVibPinState = HIGH;
volatile bool newWheelPulseFromIsr = false;

// Clignotants (style conservé à l'identique)
unsigned long lastBlinkCycle = 0;
float blinkMinSpeedKmh = 0.0f;

// Vitesse & distance (protégées)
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

// Anti-spam télémétrie
bool zeroSpeedSentForStop = false;
float lastSentDistanceKm = -1.0f;
unsigned long lastTelemetryFast = 0;

// Tron
unsigned long tronTransitMs = 2000;
unsigned long tronCycleStartMs = 0;

// Noël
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
float xmasScrollPos = 0.0f;
unsigned long lastXmasAnimMs = 0;

// Launch Control
unsigned long lcEnterMs = 0;
int lcTargetSpeedKmh = 40;
unsigned long lcBrakePressStartMs = 0;
unsigned long lcTimerStartMs = 0;
float lcRecordedSec = 0.0f;
bool lcShowingResult = false;
unsigned long lcResultShowUntilMs = 0;

// Clock & buffers
unsigned long lastClockTimestamp = 0;
String bleStreamBuffer = "";
String usbBuffer = "";
String bleLineAccumulator = "";

// =========================================================================
// 5. HELPERS PWM PHARES 12 V, SIRÈNE ACTIVE, BUZZER & LISSAGE
// =========================================================================
static float smoothstep01(float x) {
  x = constrain(x, 0.0f, 1.0f);
  return x * x * (3.0f - 2.0f * x);
}

void setHeadlightsPwm(uint8_t dutyM, uint8_t dutyC) {
  ledcWrite(PIN_HP_M, dutyM);
  ledcWrite(PIN_HP_C, dutyC);
}

void setSirenActive(bool on) {
  digitalWrite(PIN_EXT_12, on ? HIGH : LOW);
}

void setPassiveBuzzerTone(uint32_t freqHz, uint8_t duty = 128) {
  if (freqHz == 0) {
    ledcWriteTone(PIN_BUZ, 0);
    ledcWrite(PIN_BUZ, 0);
    return;
  }
  ledcWriteTone(PIN_BUZ, freqHz);
  ledcWrite(PIN_BUZ, duty);
}

// =========================================================================
// 6. INTERRUPTION CAPTEUR ROUE (ISR) AVEC ANTI-REBOND 90 ms
// =========================================================================
void IRAM_ATTR onWheelPulse() {
  unsigned long now = micros();
  if (lastWheelPulseMicros == 0) {
    lastWheelPulseMicros = now;
    totalWheelRevs++;
    newWheelPulseFromIsr = true;
    return;
  }
  unsigned long delta = now - lastWheelPulseMicros;
  if (delta >= WHEEL_DEBOUNCE_US) {
    wheelDeltaMicros = delta;
    lastWheelPulseMicros = now;
    totalWheelRevs++;
    newWheelPulse = true;
    newWheelPulseFromIsr = true;
  }
}

// =========================================================================
// 7. ÉMISSION SÉCURISÉE (SANS ENVOI HORS CONNEXION, CHUNKÉE)
// =========================================================================
bool isBleReadyToNotify() {
  if (pServer == nullptr || pTxChar == nullptr) return false;
  if (activeBleClients <= 0) return false;
  if (pServer->getConnectedCount() == 0) return false;
  return true;
}

void sendFrame(const String& frameBody) {
  String out = frameBody;
  if (!out.endsWith("\n")) {
    out += "\n";
  }
  Serial.print(out);

  if (!isBleReadyToNotify()) return;

  uint16_t mtu = bleNegotiatedMtu;
  size_t maxChunk = (mtu > 23) ? std::min<size_t>(mtu - 3, 180) : 20;
  const size_t totalLen = out.length();
  size_t offset = 0;

  while (offset < totalLen) {
    size_t chunkLen = std::min(maxChunk, totalLen - offset);
    pTxChar->setValue((const uint8_t*)(out.c_str() + offset), chunkLen);
    pTxChar->notify();
    offset += chunkLen;
  }
}

void logDebug(const String& tag, const String& msg) {
  Serial.println("[" + tag + "] " + msg);
}

// =========================================================================
// 8. NIMBLE SERVER & CALLBACKS (NOM FIXE, SANS WHITELIST)
// =========================================================================
class BikeServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* server, NimBLEConnInfo& connInfo) override {
    (void)server;
    portENTER_CRITICAL(&bleMux);
    activeBleClients++;
    bleNegotiatedMtu = (connInfo.getMTU() > 0) ? connInfo.getMTU() : 23;
    absenceTimerRunning = false;
    pendingAbsenceCheck = false;
    pendingAppUnlock = true;
    portEXIT_CRITICAL(&bleMux);

    logDebug("BLE", "Client connecté (actifs=" + String(activeBleClients) + ")");
    NimBLEDevice::startAdvertising();
  }

  void onMTUChange(uint16_t MTU, NimBLEConnInfo& connInfo) override {
    (void)connInfo;
    portENTER_CRITICAL(&bleMux);
    bleNegotiatedMtu = (MTU > 0) ? MTU : 23;
    portEXIT_CRITICAL(&bleMux);
  }

  void onDisconnect(NimBLEServer* server, NimBLEConnInfo& connInfo, int reason) override {
    (void)server;
    (void)connInfo;
    (void)reason;
    portENTER_CRITICAL(&bleMux);
    if (activeBleClients > 0) activeBleClients--;
    if (activeBleClients == 0) {
      bleNegotiatedMtu = 23;
      pendingAbsenceCheck = true;
    }
    portEXIT_CRITICAL(&bleMux);

    logDebug("BLE", "Déconnexion (actifs=" + String(activeBleClients) + ")");
    NimBLEDevice::startAdvertising();
  }
};

class BikeRxCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* pCharacteristic, NimBLEConnInfo& connInfo) override {
    (void)connInfo;
    std::string rxValue = pCharacteristic->getValue();
    if (rxValue.empty()) return;

    portENTER_CRITICAL(&bleMux);
    bleStreamBuffer.concat(rxValue.c_str(), rxValue.length());
    portEXIT_CRITICAL(&bleMux);
  }
};

void initNimBLE() {
  NimBLEDevice::init(BLE_DEFAULT_NAME);
  NimBLEDevice::setPower(ESP_PWR_LVL_P6);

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
  pAdvertising->setName(BLE_DEFAULT_NAME);
  pAdvertising->start();

  logDebug("BLE", "NimBLE actif (nom fixe) : " BLE_DEFAULT_NAME);
}

// =========================================================================
// 9. GESTION ALARME, DÉVERROUILLAGE & MODES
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
  setHeadlightsPwm(0, 0);
  FastLED.clear();
  FastLED.show();
}

void stopAlarmOutputs() {
  setSirenActive(false);
  setPassiveBuzzerTone(0, 0);
  setHeadlightsPwm(0, 0);
  alarmLvl1BeepUntilMs = 0;
  alarmExitingSmooth = false;
}

void enterAlarmLevel1(const String& originType, unsigned long nowMs) {
  alarmState = ALARM_LEVEL1;
  alarmLvl1StartMs = nowMs;
  alarmLvl1BeepUntilMs = nowMs + 500;
  alarmExitingSmooth = false;
  setSirenActive(false);
  if (originType.length() > 0) {
    alarmOriginType = originType;
    alarmOriginTimestamp = lastClockTimestamp;
    sendFrame("typealarme:" + alarmOriginType);
  }
}

void enterAlarmLevel2(const String& originTypeIfDirect, unsigned long nowMs) {
  alarmState = ALARM_LEVEL2;
  alarmLvl2StartMs = nowMs;
  alarmLvl2LastRetriggerMs = nowMs;
  alarmLvl1BeepUntilMs = 0;
  alarmExitingSmooth = false;
  if (alarmOriginType.length() == 0 && originTypeIfDirect.length() > 0) {
    alarmOriginType = originTypeIfDirect;
    alarmOriginTimestamp = lastClockTimestamp;
    sendFrame("typealarme:" + alarmOriginType);
  }
}

void setBikeLocked(bool locked, bool playUnlockWave = true) {
  unsigned long now = millis();
  if (locked) {
    bikeLocked = true;
    unlockWaveActive = false;
    currentBlinker = BLINK_NONE;
    fullBikeColorActive = false;
    lcShowingResult = false;
    resetMusicBands();
    stopAlarmOutputs();
    alarmState = ALARM_ARMING;
    alarmArmStartMs = now;
    alarmOriginType = "";
    sendFrame("lock:true");
  } else {
    bool wasLocked = bikeLocked;
    bikeLocked = false;
    alarmState = ALARM_STANDBY;
    stopAlarmOutputs();
    zeroSpeedSentForStop = false;
    if (wasLocked && playUnlockWave) {
      unlockWaveActive = true;
      unlockWaveStartMs = now;
    } else {
      clearAllStripsAndHeadlights();
    }
    sendFrame("lock:false");
  }
}

void setMode(OperatingMode nextMode, const char* ackFrame) {
  if (currentOpMode != nextMode) {
    if (!bikeLocked) {
      clearAllStripsAndHeadlights();
    }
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
// 10. PARSING DES COMMANDES (DÉLIMITÉES PAR '\n')
// =========================================================================
void processCommand(String cmd) {
  cmd.replace("\r", "");
  cmd.trim();
  if (cmd.length() == 0) return;
  logDebug("RX_CMD", cmd);

  unsigned long now = millis();

  if (cmd == "S:LOCK") {
    setBikeLocked(true, false);
    return;
  }
  else if (cmd == "S:UNLOCK") {
    setBikeLocked(false, true);
    return;
  }
  else if (cmd == "S:TOGLOCK") {
    setBikeLocked(!bikeLocked, true);
    return;
  }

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
    if (!bikeLocked) {
      clearAllStripsAndHeadlights();
    }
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

  else if (cmd.startsWith("C:COL:")) {
    String hexStr = cmd.substring(6);
    hexStr.trim();
    if (hexStr.startsWith("#")) hexStr.remove(0, 1);
    if (hexStr.length() == 6) {
      long hexVal = strtol(hexStr.c_str(), nullptr, 16);
      CRGB parsedColor = CRGB((hexVal >> 16) & 0xFF, (hexVal >> 8) & 0xFF, hexVal & 0xFF);

      if (currentOpMode == MODE_PRESET2) {
        tronColor = parsedColor;
        fullBikeColorActive = false;
      } else {
        fullBikeColor = parsedColor;
        if (!bikeLocked && currentLightMode != LIGHT_INHIBIT) {
          currentOpMode = MODE_NORMAL;
          fullBikeColorActive = true;
        }
      }
      sendFrame("color:" + hexStr);
    }
  }
  else if (cmd.startsWith("C:BRI:")) {
    int bri = cmd.substring(6).toInt();
    customBrightness = (uint8_t)constrain(bri, 0, 255);
    sendFrame("bri:" + String(customBrightness));
  }

  else if (cmd == "C:N") {
    fullBikeColorActive = false;
    setMode(MODE_NORMAL, "mode:normal");
  }
  else if (cmd == "C:P1") setMode(MODE_PRESET1, "preset:1");
  else if (cmd == "C:P2") setMode(MODE_PRESET2, "preset:2");
  else if (cmd == "C:P3") setMode(MODE_PRESET3, "preset:3");
  else if (cmd == "C:P4") setMode(MODE_PRESET4, "preset:4");
  else if (cmd == "C:LC") {
    if (!bikeLocked && currentLightMode != LIGHT_INHIBIT) {
      setMode(MODE_LAUNCH_CONTROL, "mode:lc");
    }
  }

  else if (cmd == "M:1" || cmd == "1") setMode(MODE_MUSIC1, "music:1");
  else if (cmd == "M:2" || cmd == "2") setMode(MODE_MUSIC2, "music:2");
  else if (cmd == "M:3" || cmd == "3") setMode(MODE_MUSIC3, "music:3");
  else if (cmd.startsWith("M:") || cmd.startsWith("m:")) {
    String payload = cmd.substring(2);
    payload.trim();
    for (unsigned int i = 0; i < payload.length(); i++) {
      char ch = payload.charAt(i);
      if (ch == 'A' || ch == 'a' || ch == 'B' || ch == 'b' || ch == 'C' || ch == 'c') {
        registerMusicHit(ch, now);
      } else if (ch == '1') setMode(MODE_MUSIC1, "music:1");
      else if (ch == '2') setMode(MODE_MUSIC2, "music:2");
      else if (ch == '3') setMode(MODE_MUSIC3, "music:3");
    }
  }
  else if (cmd == "A" || cmd == "a" || cmd == "B" || cmd == "b" || cmd == "C" || cmd == "c") {
    registerMusicHit(cmd.charAt(0), now);
  }

  else if (cmd.startsWith("Clo:")) {
    lastClockTimestamp = (unsigned long)strtoul(cmd.substring(4).c_str(), nullptr, 10);
    logDebug("CLOCK", "Timestamp reçu : " + String(lastClockTimestamp));
  }
}

void pollInputs() {
  unsigned long now = millis();

  bool doUnlock = false;
  bool startAbsence = false;
  int bleCount = 0;

  portENTER_CRITICAL(&bleMux);
  bleCount = activeBleClients;
  if (pendingAppUnlock) {
    pendingAppUnlock = false;
    doUnlock = true;
  }
  if (pendingAbsenceCheck) {
    pendingAbsenceCheck = false;
    if (bleCount == 0) {
      startAbsence = true;
    }
  }
  portEXIT_CRITICAL(&bleMux);

  if (doUnlock) {
    setBikeLocked(false, true);
  }

  if (bleCount > 0) {
    absenceTimerRunning = false;
    lastBleSeenMs = now;
  } else if (startAbsence && !bikeLocked) {
    absenceTimerRunning = true;
    lastBleSeenMs = now;
  }

  if (absenceTimerRunning && !bikeLocked && (now - lastBleSeenMs) >= ABSENCE_LOCK_DELAY_MS) {
    absenceTimerRunning = false;
    setBikeLocked(true, false);
  }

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
// 11. CAPTEURS, ALARME & TÉLÉMÉTRIE (SANS SPAM À L'ARRÊT)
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
  if (currentOpMode != MODE_LAUNCH_CONTROL || bikeLocked) return;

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
    } else if (lcState == LC_VALIDATING_HOLD) {
      lcState = LC_PREP_READY;
      sendFrame("lc_state:ready");
    } else if (lcState == LC_SECOND_HOLD) {
      lcState = LC_RUNNING_TIMER;
      lcTimerStartMs = nowMs;
      sendFrame("lc_state:running");
    }
  }
}

void updateAlarmMachine(unsigned long now, bool brakePressedEdge, bool vibChangedEdge, bool wheelPulseEdge) {
  if (!bikeLocked) return;

  if (alarmExitingSmooth) {
    if ((now - alarmExitFadeStartMs) >= ALARM_RAMP_OUT_MS) {
      stopAlarmOutputs();
      alarmState = ALARM_STANDBY;
    }
    return;
  }

  if (alarmState == ALARM_ARMING) {
    if ((now - alarmArmStartMs) >= ALARM_ARM_FADE_MS) {
      stopAlarmOutputs();
      alarmState = ALARM_STANDBY;
    }
  }
  else if (alarmState == ALARM_STANDBY) {
    if (wheelPulseEdge) {
      enterAlarmLevel2("whe", now);
    } else if (brakePressedEdge) {
      enterAlarmLevel1("break", now);
    } else if (vibChangedEdge) {
      enterAlarmLevel1("vib", now);
    }
  }
  else if (alarmState == ALARM_LEVEL1) {
    unsigned long elapsed1 = now - alarmLvl1StartMs;
    if (wheelPulseEdge) {
      enterAlarmLevel2("", now);
    } else if (elapsed1 >= ALARM_LVL1_COOLDOWN && (brakePressedEdge || vibChangedEdge)) {
      enterAlarmLevel2("", now);
    } else if (elapsed1 >= ALARM_LVL1_MS) {
      alarmExitingSmooth = true;
      alarmExitFadeStartMs = now;
      setSirenActive(false);
    }
  }
  else if (alarmState == ALARM_LEVEL2) {
    unsigned long elapsed2 = now - alarmLvl2StartMs;
    if ((now - alarmLvl2LastRetriggerMs) >= ALARM_LVL2_COOLDOWN &&
        (wheelPulseEdge || brakePressedEdge || vibChangedEdge)) {
      alarmLvl2StartMs = now;
      alarmLvl2LastRetriggerMs = now;
      elapsed2 = 0;
    }
    if (elapsed2 >= ALARM_LVL2_MS) {
      enterAlarmLevel1("", now);
    }
  }
}

void updateSensorsAndTelemetry() {
  unsigned long now = millis();
  unsigned long nowUs = micros();

  bool brakePressedEdge = false;
  bool vibChangedEdge = false;
  bool wheelPulseEdge = false;

  bool sampleBrk = readBrakePinRaw();
  if (sampleBrk != lastRawBrakeReading) {
    lastRawBrakeReading = sampleBrk;
    lastBrakeDebounceMs = now;
  }
  if ((now - lastBrakeDebounceMs) >= BRAKE_DEBOUNCE_MS) {
    if (sampleBrk != isBraking) {
      bool prevBrk = isBraking;
      isBraking = sampleBrk;
      if (!prevBrk && isBraking) {
        brakePressedEdge = true;
      }
      handleLaunchControlBrakeEdge(isBraking, now);

      if (!bikeLocked && isBraking != lastBrakeState) {
        lastBrakeState = isBraking;
        sendFrame((currentLightMode == LIGHT_INHIBIT || !isBraking) ? "break:false" : "break:true");
      }
    }
  }

  if (!bikeLocked && currentOpMode == MODE_LAUNCH_CONTROL && isBraking) {
    unsigned long heldMs = now - lcBrakePressStartMs;
    if (lcState == LC_SELECT_TARGET && heldMs >= 1000) {
      lcState = LC_VALIDATING_HOLD;
      sendFrame("lc_state:validated");
    } else if (lcState == LC_PREP_READY && heldMs >= 35) {
      lcState = LC_SECOND_HOLD;
    }
  }

  int vibPin = digitalRead(PIN_SW_VIB);
  if (vibPin != lastVibPinState) {
    lastVibPinState = vibPin;
    vibChangedEdge = true;
    vibChangeTimes[vibChangeHead] = now;
    vibChangeHead = (vibChangeHead + 1) % 16;

    int changesLastSec = 0;
    for (int i = 0; i < 16; i++) {
      if (vibChangeTimes[i] > 0 && (now - vibChangeTimes[i]) <= 1000) {
        changesLastSec++;
      }
    }
    if (!bikeLocked && currentOpMode == MODE_PRESET3 && currentLightMode != LIGHT_INHIBIT && changesLastSec < 2) {
      spawnChristmasDots(now);
    }
  }

  bool pulseReady = false;
  unsigned long deltaUs = 0;
  unsigned long revsCopy = 0;
  unsigned long lastPulseCopy = 0;

  noInterrupts();
  if (newWheelPulseFromIsr) {
    newWheelPulseFromIsr = false;
    wheelPulseEdge = true;
  }
  if (newWheelPulse) {
    newWheelPulse = false;
    pulseReady = true;
    deltaUs = wheelDeltaMicros;
  }
  revsCopy = totalWheelRevs;
  lastPulseCopy = lastWheelPulseMicros;
  interrupts();

  if (pulseReady && deltaUs > 0) {
    float speedMs = WHEEL_CIRC_M / (deltaUs / 1000000.0f);
    float rawSpeedKmh = speedMs * 3.6f;

    if (rawSpeedKmh < MIN_VALID_SPEED_KMH) {
      currentSpeedKmh = 0.0f;
    } else if (rawSpeedKmh <= MAX_PLAUSIBLE_SPEED_KMH) {
      float clampedSample = std::min(rawSpeedKmh, MAX_SPEED_KMH);
      currentSpeedKmh = (currentSpeedKmh <= 0.0f)
                            ? clampedSample
                            : (0.65f * clampedSample + 0.35f * currentSpeedKmh);
      currentSpeedKmh = constrain(currentSpeedKmh, 0.0f, MAX_SPEED_KMH);

      if (speedMs > 0.05f) {
        unsigned long computedMs = (unsigned long)((TRON_DISTANCE_M / speedMs) * 1000.0f);
        tronTransitMs = constrain(computedMs, 150UL, 8000UL);
      }
    }
    totalDistanceKm = (revsCopy * WHEEL_CIRC_M) / 1000.0f;

    if (currentSpeedKmh >= MIN_VALID_SPEED_KMH) {
      lastRollActiveMs = now;
      zeroSpeedSentForStop = false;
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

  if (lastPulseCopy == 0 || (nowUs - lastPulseCopy) > WHEEL_STOP_TIMEOUT_US) {
    currentSpeedKmh = 0.0f;
    if (isRolling) {
      isRolling = false;
      rollStateChangedMs = now;
    }
  }

  updateAlarmMachine(now, brakePressedEdge, vibChangedEdge, wheelPulseEdge);
  if (bikeLocked) {
    return;
  }

  // Synchronisation rampes avant (ecoBrightnessFactor) et SCA (10 s)
  if (!hasEverRolled || !isRolling) {
    unsigned long stopElapsed = now - rollStateChangedMs;
    float s = smoothstep01((float)stopElapsed / (float)ECO_RAMP_MS);
    ecoBrightnessFactor = 1.0f - 0.50f * s;
  } else {
    unsigned long rollElapsed = now - rollStateChangedMs;
    float s = smoothstep01((float)rollElapsed / (float)ECO_RAMP_MS);
    ecoBrightnessFactor = 0.50f + 0.50f * s;
  }

  if (currentLightMode == LIGHT_INHIBIT || currentLightMode == LIGHT_LOW) {
    scaFadeFactor = 0.0f;
  } else if (currentLightMode == LIGHT_HIGH) {
    scaFadeFactor = 1.0f;
  } else {
    if (!hasEverRolled || !isRolling) {
      unsigned long stopElapsed = now - rollStateChangedMs;
      float s = smoothstep01((float)stopElapsed / (float)SCA_FADEOUT_MS);
      scaFadeFactor = 1.0f - s;
    } else {
      scaFadeFactor = 0.0f;
    }
  }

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

  // Télémétrie : pas de spam à l'arrêt, pas d'envoi si déconnecté
  if (!isBleReadyToNotify()) return;

  if (currentOpMode == MODE_LAUNCH_CONTROL && lcShowingResult && now < lcResultShowUntilMs) {
    if ((now - lastTelemetryFast) >= 2000) {
      lastTelemetryFast = now;
      sendFrame("speed:" + String(lcRecordedSec, 1) + "s");
    }
    return;
  }

  if (currentSpeedKmh < MIN_VALID_SPEED_KMH) {
    if (!zeroSpeedSentForStop) {
      zeroSpeedSentForStop = true;
      lastTelemetryFast = now;
      sendFrame("speed:0.0");
      if (fabsf(totalDistanceKm - lastSentDistanceKm) >= 0.01f) {
        lastSentDistanceKm = totalDistanceKm;
        sendFrame("distance:" + String(totalDistanceKm, 2));
      }
    }
    return;
  }

  if ((now - lastTelemetryFast) >= 2000) {
    lastTelemetryFast = now;
    float clampedOut = constrain(currentSpeedKmh, 0.0f, MAX_SPEED_KMH);
    sendFrame("speed:" + String(clampedOut, 1));
    if (fabsf(totalDistanceKm - lastSentDistanceKm) >= 0.01f) {
      lastSentDistanceKm = totalDistanceKm;
      sendFrame("distance:" + String(totalDistanceKm, 2));
    }
  }
}

// =========================================================================
// 12. HELPERS DE RENDU & ANIMATIONS VERROU / DÉVERROU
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

bool renderUnlockWave(unsigned long now) {
  unsigned long elapsed = now - unlockWaveStartMs;
  if (elapsed >= UNLOCK_WAVE_MS) {
    unlockWaveActive = false;
    setHeadlightsPwm(0, 0);
    return false;
  }

  float p = (float)elapsed / (float)UNLOCK_WAVE_MS;
  float env = sinf(p * 3.14159265f);
  uint8_t baseHue = (uint8_t)(p * 255.0f);

  FastLED.setBrightness(255);
  FastLED.clear();

  for (int i = 0; i < PX_SCA; i++) {
    leds_SCA[i] = CHSV((uint8_t)(baseHue + i * 16), 220, (uint8_t)(255 * env));
  }

  float forkWave = constrain((p - 0.12f) / 0.55f, 0.0f, 1.0f);
  for (int i = 0; i < PX_FA_L; i++) {
    float pos = 1.0f - ((float)i / std::max(1, PX_FA_L - 1));
    float dist = fabsf(pos - forkWave);
    float v = (dist < 0.35f) ? (1.0f - dist / 0.35f) : 0.0f;
    CRGB col = CHSV((uint8_t)(baseHue + 35 + i * 7), 210, (uint8_t)(255 * v * env));
    leds_AV_L[PX_GD_L + i] = col;
    leds_AV_R[PX_GD_R + i] = col;
  }

  float gdWave = constrain((p - 0.30f) / 0.55f, 0.0f, 1.0f);
  for (int i = 0; i < PX_GD_L; i++) {
    float pos = (float)i / std::max(1, PX_GD_L - 1);
    float dist = fabsf(pos - gdWave);
    float v = (dist < 0.45f) ? (1.0f - dist / 0.45f) : 0.0f;
    CRGB col = CHSV((uint8_t)(baseHue + 90 + i * 14), 200, (uint8_t)(255 * v * env));
    leds_AV_L[i] = col;
    setRightHandlebarPixel(i, col);
  }

  for (int i = 0; i < PX_HC_L; i++) {
    leds_HC_L[i] = CHSV((uint8_t)(baseHue + 120 + i * 10), 210, (uint8_t)(210 * env));
    leds_HCR_SYS[i] = CHSV((uint8_t)(baseHue + 120 + i * 10), 210, (uint8_t)(210 * env));
  }
  for (int i = 0; i < PX_SEL; i++) {
    leds_SEL[i] = CHSV((uint8_t)(baseHue + 160 + i * 8), 210, (uint8_t)(200 * env));
  }
  for (int i = 0; i < PX_AR_L; i++) {
    float pos = 1.0f - ((float)i / std::max(1, PX_AR_L - 1));
    float dist = fabsf(pos - forkWave);
    float v = (dist < 0.35f) ? (1.0f - dist / 0.35f) : 0.0f;
    CRGB col = CHSV((uint8_t)(baseHue + 180 + i * 5), 210, (uint8_t)(240 * v * env));
    leds_AR_L[i] = col;
    leds_AR_R[i] = col;
  }

  setHeadlightsPwm(0, (uint8_t)(160.0f * env));
  FastLED.show();
  return true;
}

void renderSysGauge(bool dimGreenMode) {
  int sysStartIdx = PX_HC_R;
  int sysLastIdx = TOTAL_HCR_SYS - 1;
  int speedBarCount = PX_SYS - 1;

  float clampedSpeed = constrain(currentSpeedKmh, 0.0f, MAX_SPEED_KMH);

  if (dimGreenMode && clampedSpeed <= 0.5f) {
    for (int i = 0; i < PX_SYS; i++) {
      leds_HCR_SYS[sysStartIdx + i] = CRGB(0, 26, 0);
    }
    return;
  }

  if (speedBarCount > 0) {
    float ratio = clampedSpeed / MAX_SPEED_KMH;
    int litPixels = (int)lroundf(ratio * (float)speedBarCount);
    litPixels = constrain(litPixels, 0, speedBarCount);
    uint8_t bri = (currentLightMode != LIGHT_OFF) ? (SYS_MAX_BRIGHT / 2) : SYS_MAX_BRIGHT;

    for (int i = 0; i < speedBarCount; i++) {
      if (i < litPixels) {
        uint8_t hue = (uint8_t)map(i, 0, std::max(1, speedBarCount - 1), 160, 0);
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
    setHeadlightsPwm(0, 0);
    return;
  }
  if (currentLightMode == LIGHT_OFF) {
    setHeadlightsPwm(0, 0);
  } else if (currentLightMode == LIGHT_LOW) {
    setHeadlightsPwm(0, customBrightness);
  } else if (currentLightMode == LIGHT_HIGH) {
    setHeadlightsPwm(customBrightness, customBrightness);
  }
}

// =========================================================================
// 13. RENDU ALARME PRIORITAIRE & VERROUILLAGE SOBRE
// =========================================================================
void renderAlarmPriority(unsigned long now) {
  FastLED.setBrightness(255);
  FastLED.clear();

  float exitFactor = 1.0f;
  if (alarmExitingSmooth) {
    unsigned long outElapsed = now - alarmExitFadeStartMs;
    exitFactor = 1.0f - smoothstep01((float)outElapsed / (float)ALARM_RAMP_OUT_MS);
  }

  if (alarmState == ALARM_ARMING) {
    unsigned long elapsed = now - alarmArmStartMs;
    float p = constrain((float)elapsed / (float)ALARM_ARM_FADE_MS, 0.0f, 1.0f);
    uint8_t fadeBri = (uint8_t)((1.0f - smoothstep01(p)) * 140.0f);

    setPassiveBuzzerTone(0, 0);
    setSirenActive(false);
    setHeadlightsPwm(0, (uint8_t)(fadeBri * 0.4f));

    CRGB subtle = CRGB(fadeBri, (uint8_t)(fadeBri * 0.85f), fadeBri);
    fill_solid(leds_AV_L, TOTAL_AV_L, subtle);
    fill_solid(leds_AV_R, TOTAL_AV_R, subtle);
    fill_solid(leds_HC_L, TOTAL_HC_L, subtle);
    fill_solid(leds_HCR_SYS, TOTAL_HCR_SYS, subtle);
    fill_solid(leds_SCA, TOTAL_SCA, subtle);
    fill_solid(leds_SEL, TOTAL_SEL, subtle);
    fill_solid(leds_AR_L, TOTAL_AR_L, subtle);
    fill_solid(leds_AR_R, TOTAL_AR_R, subtle);
  }
  else if (alarmState == ALARM_STANDBY) {
    setPassiveBuzzerTone(0, 0);
    setSirenActive(false);
    setHeadlightsPwm(0, 0);

    int sysLastIdx = TOTAL_HCR_SYS - 1;
    uint8_t blueVal = beatsin8(18, 0, 5);
    leds_HCR_SYS[sysLastIdx] = CRGB(0, 0, blueVal);
  }
  else if (alarmState == ALARM_LEVEL1) {
    setSirenActive(false);

    float inFactor = smoothstep01((float)(now - alarmLvl1StartMs) / (float)ALARM_RAMP_IN_MS);
    float env = inFactor * exitFactor;

    if (!alarmExitingSmooth && now < alarmLvl1BeepUntilMs) {
      uint32_t sweepHz = map((now - alarmLvl1StartMs) % 500, 0, 500, 900, 2200);
      setPassiveBuzzerTone(sweepHz, 150);
    } else {
      setPassiveBuzzerTone(0, 0);
    }

    uint8_t wave = (uint8_t)(beatsin8(24, 15, 255) * env);
    setHeadlightsPwm(wave, (uint8_t)(wave * 0.7f));

    CRGB c = CRGB(wave, 0, 0);
    fill_solid(leds_AV_L, TOTAL_AV_L, c);
    fill_solid(leds_AV_R, TOTAL_AV_R, c);
    fill_solid(leds_HC_L, TOTAL_HC_L, c);
    fill_solid(leds_HCR_SYS, TOTAL_HCR_SYS, c);
    fill_solid(leds_SCA, TOTAL_SCA, c);
    fill_solid(leds_SEL, TOTAL_SEL, c);
    fill_solid(leds_AR_L, TOTAL_AR_L, c);
    fill_solid(leds_AR_R, TOTAL_AR_R, c);
  }
  else if (alarmState == ALARM_LEVEL2) {
    unsigned long elapsed2 = now - alarmLvl2StartMs;
    float inFactor = constrain((float)elapsed2 / (float)ALARM_RAMP_IN_MS, 0.2f, 1.0f);

    bool sirenPulseOn = ((now / ALARM_SIREN_HALF_MS) % 2) == 0;
    setSirenActive(sirenPulseOn);

    uint32_t sirenFreq = 1400 + (uint32_t)(((sin8((uint8_t)((now / 3) & 0xFF)) / 255.0f) * 2200.0f));
    setPassiveBuzzerTone(sirenFreq, 200);

    uint8_t slot = (now / 55) % 4;
    CRGB flashCol = CRGB::Black;
    uint8_t hpDuty = 0;
    if (slot == 0) {
      flashCol = CRGB(255, 0, 0);
      hpDuty = (uint8_t)(255 * inFactor);
    } else if (slot == 1) {
      flashCol = CRGB(255, 255, 255);
      hpDuty = (uint8_t)(90 * inFactor);
    } else if (slot == 2) {
      flashCol = CRGB(255, 0, 0);
      hpDuty = (uint8_t)(255 * inFactor);
    } else {
      flashCol = CRGB::Black;
      hpDuty = 0;
    }

    setHeadlightsPwm(hpDuty, hpDuty);

    fill_solid(leds_AV_L, TOTAL_AV_L, flashCol);
    fill_solid(leds_AV_R, TOTAL_AV_R, flashCol);
    fill_solid(leds_HC_L, TOTAL_HC_L, flashCol);
    fill_solid(leds_HCR_SYS, TOTAL_HCR_SYS, flashCol);
    fill_solid(leds_SCA, TOTAL_SCA, flashCol);
    fill_solid(leds_SEL, TOTAL_SEL, flashCol);
    fill_solid(leds_AR_L, TOTAL_AR_L, flashCol);
    fill_solid(leds_AR_R, TOTAL_AR_R, flashCol);
  }

  FastLED.show();
}

// =========================================================================
// 14. RENDU MODE NORMAL, PRESETS 1..4, LAUNCH CONTROL & MUSIQUE
// =========================================================================
void renderNormalMode() {
  CRGB gabaritCol = CRGB(255, 110, 0);
  CRGB whiteDrv = CRGB(245, 245, 245);
  CRGB colorRed50 = CRGB(255, 0, 0).nscale8(128);
  CRGB colorRed100 = CRGB(255, 0, 0);

  if (fullBikeColorActive) {
    fill_solid(leds_AV_L, TOTAL_AV_L, fullBikeColor);
    fill_solid(leds_AV_R, TOTAL_AV_R, fullBikeColor);
    fill_solid(leds_HC_L, TOTAL_HC_L, fullBikeColor);
    fill_solid(leds_HCR_SYS, TOTAL_HCR_SYS, fullBikeColor);
    fill_solid(leds_SCA, TOTAL_SCA, fullBikeColor);
    fill_solid(leds_SEL, TOTAL_SEL, fullBikeColor);
    fill_solid(leds_AR_L, TOTAL_AR_L, fullBikeColor);
    fill_solid(leds_AR_R, TOTAL_AR_R, fullBikeColor);
    return;
  }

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
    fillSegment(leds_AV_L, PX_GD_L + halfForkL, PX_FA_L - halfForkL, gabaritCol);

    fillSegment(leds_AV_R, 0, PX_GD_R, whiteDrv);
    fillSegment(leds_AV_R, PX_GD_R, halfForkR, whiteDrv);
    fillSegment(leds_AV_R, PX_GD_R + halfForkR, PX_FA_R - halfForkR, gabaritCol);

    fillSegment(leds_HC_L, 0, PX_HC_L, gabaritCol);
    fillSegment(leds_HCR_SYS, 0, PX_HC_R, gabaritCol);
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

  CRGB trailBase = tronColor;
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
  uint32_t tUs = micros();
  uint32_t phase = tUs / 12000UL;

  auto glitchFill = [&](CRGB* strip, int len, uint32_t seedSalt) {
    for (int i = 0; i < len; i++) {
      uint32_t h = (phase * 2654435761UL) ^ ((uint32_t)(i + 1) * 2246822519UL) ^ (seedSalt * 3266489917UL);
      h ^= (h >> 13);
      h *= 1274126177UL;
      h ^= (h >> 16);

      if ((h & 0x7U) == 0U) {
        strip[i] = CRGB::Black;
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

  uint32_t hpSlot = (tUs / 14000UL) % 7UL;
  uint8_t dutyM = (hpSlot == 0UL || hpSlot == 2UL || hpSlot == 5UL) ? 255 : 0;
  uint8_t dutyC = (hpSlot == 1UL || hpSlot == 2UL || hpSlot == 4UL) ? 255 : 0;
  setHeadlightsPwm(dutyM, dutyC);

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

void applyMusicOverlays(unsigned long nowMs) {
  FastLED.clear();
  setHeadlightsPwm(0, 0);

  if (currentOpMode == MODE_MUSIC1) {
    if (bassBand.level > 0) {
      uint8_t lvl = bassBand.level;
      int wavePos = (int)(((nowMs - bassBand.lastHitMs) % 360) * (PX_AR_L + PX_FA_L) / 360UL);
      CRGB shockCol = CRGB(lvl, 0, (uint8_t)(lvl / 2));
      for (int i = 0; i < PX_FA_L; i++) {
        uint8_t d = (uint8_t)std::max(0, 255 - abs(i - wavePos) * 36);
        CRGB c = shockCol.nscale8(d);
        leds_AV_L[PX_GD_L + i] = c;
        leds_AV_R[PX_GD_R + i] = c;
      }
      for (int i = 0; i < PX_AR_L; i++) {
        uint8_t d = (uint8_t)std::max(0, 255 - abs(i - wavePos) * 28);
        CRGB c = shockCol.nscale8(d);
        leds_AR_L[i] = c;
        leds_AR_R[i] = c;
      }
      if (bassBand.strongHit && (nowMs - bassBand.lastHitMs) < 120) {
        setHeadlightsPwm(0, lvl);
        fillSegment(leds_SCA, 0, PX_SCA, CRGB(lvl, 0, (uint8_t)(lvl / 2)));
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
    }
    if (trebleBand.level > 0) {
      uint8_t lvl = trebleBand.level;
      CRGB spkCol = CRGB(lvl, lvl, (uint8_t)(lvl / 2));
      uint16_t s = musicSparkSeed;
      for (int i = 0; i < PX_HC_L; i++) {
        if (((s >> (i % 15)) & 1U) != 0) leds_HC_L[i] += spkCol;
        if (((s >> ((i + 3) % 15)) & 1U) != 0) leds_HCR_SYS[i] += spkCol;
      }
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
      }
      if (bassBand.strongHit && (nowMs - bassBand.lastHitMs) < 110) {
        setHeadlightsPwm(0, lvl);
      }
    }
    if (midBand.level > 0) {
      uint8_t lvl = midBand.level;
      CRGB pingCol = CRGB(0, lvl, (uint8_t)(lvl * 0.7f));
      if (midBand.stereoSide == 0) {
        fillSegment(leds_AV_L, 0, TOTAL_AV_L, pingCol);
        fillSegment(leds_AR_L, 0, PX_AR_L, pingCol);
      } else {
        fillSegment(leds_AV_R, 0, TOTAL_AV_R, pingCol);
        fillSegment(leds_AR_R, 0, PX_AR_R, pingCol);
      }
    }
    if (trebleBand.level > 0) {
      uint8_t lvl = trebleBand.level;
      CRGB boltCol = CRGB(lvl, 0, lvl);
      fillSegment(leds_SEL, 0, PX_SEL, boltCol.nscale8(180));
    }
  }
  else if (currentOpMode == MODE_MUSIC3) {
    if (bassBand.level > 0) {
      uint8_t lvl = bassBand.level;
      uint8_t hue = (uint8_t)((nowMs / 4) & 0xFF);
      fillSegment(leds_SCA, 0, PX_SCA, CHSV(hue, 255, lvl));
      if (bassBand.strongHit && (nowMs - bassBand.lastHitMs) < 110) {
        setHeadlightsPwm(0, lvl);
      }
    }
    if (midBand.level > 0) {
      uint8_t lvl = midBand.level;
      uint8_t baseHue = (uint8_t)((nowMs / 6) & 0xFF);
      for (int i = 0; i < PX_AR_L; i++) {
        leds_AR_L[i] += CHSV((uint8_t)(baseHue + i * 6), 255, lvl);
        leds_AR_R[i] += CHSV((uint8_t)(baseHue + 128 + i * 6), 255, lvl);
      }
    }
    if (trebleBand.level > 0) {
      uint8_t lvl = trebleBand.level;
      CRGB starCol = CRGB(lvl, lvl, lvl);
      for (int i = 0; i < TOTAL_AV_L; i += 3) {
        leds_AV_L[i] += starCol;
        leds_AV_R[i] += starCol;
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
// 15. DISPATCH PRINCIPAL DES SORTIES (PRIORITÉS ABSOLUES)
// =========================================================================
void updateAllOutputs() {
  unsigned long now = millis();
  updateMusicDecay(now);

  if (bikeLocked) {
    renderAlarmPriority(now);
    return;
  }

  if (unlockWaveActive && renderUnlockWave(now)) {
    return;
  }

  if (currentLightMode == LIGHT_INHIBIT) {
    setHeadlightsPwm(0, 0);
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
    case MODE_NORMAL:         renderNormalMode(); break;
    case MODE_PRESET1:        renderPreset1Cyberpunk(); break;
    case MODE_PRESET2:        renderPreset2Tron(); break;
    case MODE_PRESET3:        renderPreset3Christmas(); break;
    case MODE_LAUNCH_CONTROL: renderLaunchControl(); break;
    default:                  renderNormalMode(); break;
  }

  FastLED.show();
}

// =========================================================================
// 16. SETUP & LOOP
// =========================================================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_EXT_12, OUTPUT);
  setSirenActive(false);

  ledcAttach(PIN_HP_M, HP_PWM_FREQ_HZ, HP_PWM_RES_BITS);
  ledcAttach(PIN_HP_C, HP_PWM_FREQ_HZ, HP_PWM_RES_BITS);
  ledcAttach(PIN_BUZ, 2000, BUZ_PWM_RES_BITS);
  setHeadlightsPwm(0, 0);
  setPassiveBuzzerTone(0, 0);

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

  unsigned long now = millis();
  lastRollActiveMs = now;
  rollStateChangedMs = now;
  tronCycleStartMs = now;
  resetMusicBands();

  initNimBLE();
  sendFrame("lock:false");
}

void loop() {
  pollInputs();
  updateSensorsAndTelemetry();
  updateAllOutputs();
}