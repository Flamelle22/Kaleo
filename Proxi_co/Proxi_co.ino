#include <Arduino.h>
#include "BluetoothSerial.h"

BluetoothSerial SerialBT;

const char* TARGET_MAC = "78:02:b7:19:42:79";
int targetRssi = -127;
bool targetFound = false;

String normMac(const char* raw) {
  String s(raw);
  s.toLowerCase();
  s.trim();
  return s;
}

void setup() {
  Serial.begin(115200);
  SerialBT.begin("ESP32_RSSI", false);
}

void loop() {
  targetFound = false;
  targetRssi = -127;

  BTScanResults* results = SerialBT.discover(5000);
  if (results) {
    for (int i = 0; i < results->getCount(); i++) {
      BTAdvertisedDevice* dev = results->getDevice(i);
      if (normMac(dev->getAddress().toString().c_str()) == TARGET_MAC) {
        targetRssi = dev->getRSSI();
        targetFound = true;
        break;
      }
    }
    SerialBT.discoverClear();
  }

  if (targetFound) {
    Serial.printf("MAC %s | RSSI: %d dBm\n", TARGET_MAC, targetRssi);
  } else {
    Serial.printf("MAC %s | RSSI: non trouve\n", TARGET_MAC);
  }
}