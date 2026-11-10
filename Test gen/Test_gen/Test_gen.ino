#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLE2902.h>

// UUIDs personnalisés pour le Service et la Caractéristique BLE
#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26aae"

bool deviceConnected = false;
unsigned long lastSendTime = 0;
const long sendInterval = 4000; // Envoie une commande aléatoire toutes les 4 secondes

BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;

// Callback pour suivre l'état de la connexion BLE
class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
        deviceConnected = true;
        Serial.println("[BLE] Appareil connecté !");
    }

    void onDisconnect(BLEServer* pServer) {
        deviceConnected = false;
        Serial.println("[BLE] Appareil déconnecté. Redémarrage de la publicité...");
        pServer->startAdvertising(); 
    }
};

// Callback lorsqu'un message est reçu depuis l'appareil connecté
class MyCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
        // Utilisation de 'String' (Arduino) au lieu de 'std::string' pour la compatibilité ESP32 v3.0+
        String value = pCharacteristic->getValue();

        if (value.length() > 0) {
            Serial.print("[BLE REÇU] Donnée : ");
            Serial.println(value);
        }
    }
};

void setup() {
    Serial.begin(115200);
    Serial.println("Initialisation de l'ESP32 BLE...");

    // 1. Initialiser l'appareil BLE avec le nom visible
    BLEDevice::init("ESP32-Dashboard-Bike");

    // 2. Créer le Serveur BLE
    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new MyServerCallbacks());

    // 3. Créer le Service BLE
    BLEService *pService = pServer->createService(SERVICE_UUID);

    // 4. Créer la Caractéristique BLE (lecture, écriture, notification)
    pCharacteristic = pService->createCharacteristic(
                        CHARACTERISTIC_UUID,
                        BLECharacteristic::PROPERTY_READ   |
                        BLECharacteristic::PROPERTY_WRITE  |
                        BLECharacteristic::PROPERTY_NOTIFY 
                      );

    // Ajouter un descripteur standard pour les notifications (CCCD)
    pCharacteristic->addDescriptor(new BLE2902());
    
    // Attacher le callback de réception
    pCharacteristic->setCallbacks(new MyCallbacks());

    // 5. Démarrer le service
    pService->start();

    // 6. Démarrer la publicité (Advertising) pour le rendre détectable
    BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06);  
    pAdvertising->setMinPreferred(0x12);
    BLEDevice::startAdvertising();
    
    Serial.println("ESP32 prêt ! En attente de connexion BLE...");
}

void loop() {
    // Génération et envoi de commandes aléatoires toutes les 4 secondes
    if (millis() - lastSendTime >= sendInterval) {
        lastSendTime = millis();
        
        int commandType = random(0, 6);
        String simulatedCommand = "";

        switch (commandType) {
            case 0: {
                int speedVal = random(0, 51);
                simulatedCommand = "speed:" + String(speedVal);
                break;
            }
            case 1: {
                int distVal = random(100, 5001);
                simulatedCommand = "distance:" + String(distVal);
                break;
            }
            case 2: {
                bool isLocked = random(0, 2) == 1;
                simulatedCommand = String("lock:") + (isLocked ? "true" : "false");
                break;
            }
            case 3: {
                bool isBreak = random(0, 2) == 1;
                simulatedCommand = String("break:") + (isBreak ? "true" : "false");
                break;
            }
            case 4: {
                bool isLight = random(0, 2) == 1;
                simulatedCommand = String("light:") + (isLight ? "true" : "false");
                break;
            }
            case 5: {
                int timeBefore = random(1, 61);
                simulatedCommand = "lastalarme:" + String(timeBefore) + "minbefore";
                break;
            }
        }

        Serial.print("[SIMULATION ENVOI] ");
        Serial.println(simulatedCommand);

        if (deviceConnected) {
            pCharacteristic->setValue(simulatedCommand.c_str());
            pCharacteristic->notify();
        }
    }
}