#include <Arduino.h>
#include "BluetoothSerial.h"

BluetoothSerial SerialBT;
static const char* KEY_MAC = "78:02:b7:19:42:79";
const unsigned long TIMEOUT_MS = 10000;

unsigned long lastSeenMs = 0;
int lastRssi = -127;

String normMac(const char* raw) {
  String s(raw);
  s.toLowerCase();
  s.trim();
  return s;
}

void pollClassicKey(uint32_t scanMs = 3000) {
  BTScanResults* results = SerialBT.discover(scanMs);
  if (results) {
    for (int i = 0; i < results->getCount(); i++) {
      BTAdvertisedDevice* dev = results->getDevice(i);
      if (normMac(dev->getAddress().toString().c_str()) == KEY_MAC) {
        lastSeenMs = millis();
        lastRssi = dev->getRSSI();
      }
    }
    SerialBT.discoverClear();
  }
}

void setup() {
  Serial.begin(115200);
  SerialBT.begin("ESP32_KeyScan", false);
}

void loop() {
  pollClassicKey(3000);

  bool detected = (lastSeenMs > 0) && ((millis() - lastSeenMs) <= TIMEOUT_MS);
  if (detected) {
    Serial.printf("CLEF: DETECTEE | RSSI: %d dBm\n", lastRssi);
  } else {
    Serial.println("CLEF: NON DETECTEE | RSSI: N/A");
  }

  delay(500);
}