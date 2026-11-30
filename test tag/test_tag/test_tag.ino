#include <WiFi.h>
#include <time.h>
#include <NimBLEDevice.h>
#include <mbedtls/aes.h>
#include <mbedtls/sha256.h>
#include <mbedtls/bignum.h>
#include <uECC.h>
#include "esp_sntp.h" // Indispensable pour vérifier le statut précis du NTP

// ... (garde tes constantes EIK, WIFI_SSID, WIFI_PASS, etc.)

void syncTime() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(SFR4D00, radilcatnebyujwubag2);
  uint32_t t0 = millis();
  
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) {
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nWi-Fi KO, restart");
    delay(1000);
    ESP.restart();
  }

  // Configuration du serveur NTP
  configTime(0, 0, "pool.ntp.org");
  
  // Attente active de la synchronisation complète SNTP (évite l'heure approximative)
  Serial.print("Attente de la synchro NTP précise");
  t0 = millis();
  while (sntp_get_sync_status() != SNTP_SYNC_STATUS_COMPLETED && millis() - t0 < 20000) {
    delay(500);
    Serial.print(".");
  }

  if (sntp_get_sync_status() != SNTP_SYNC_STATUS_COMPLETED) {
    Serial.println("\nNTP timeout, restart");
    delay(1000);
    ESP.restart();
  }

  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  Serial.println("\nHeure OK, Wi-Fi coupe");
}