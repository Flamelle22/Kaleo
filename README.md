# ⚡ Firmware ESP32 Bikonect (Bikaleo)

Firmware C++ embarqué ultra-optimisé pour microcontrôleur **ESP32**, conçu pour piloter le système d'éclairage réactif, la télémétrie temps réel et la signalisation du vélo connecté **Bikonect**. 

Le code est structuré autour d'une architecture multi-tâches non-bloquante (`millis()`, interruptions matérielles ISR) qui exploite les périphériques matériels dédiés de l'ESP32 (**8 canaux RMT**, **timers PWM LEDC**, **contrôleur NimBLE BLE UART**) afin de garantir une fluidité d'affichage constante et une réactivité instantanée sans surcharger le processeur.

---

## 🛠️ Architecture Logicielle & Performance

> [!NOTE]
> Le firmware s'exécute sur un **ESP32-WROOM-32 (38 broches)**. Toute la génération des signaux temporels stricts des rubans LED est déléguée au périphérique matériel RMT, libérant ainsi 100 % de la puissance des deux cœurs CPU pour la télémétrie et la pile Bluetooth.

```
                    ┌─────────────────────────────────────────┐
                    │            ESP32 Microcontroller        │
                    │                                         │
 ┌──────────────┐   │  ┌──────────────┐     ┌──────────────┐  │   ┌──────────────┐
 │   NimBLE     ├───┼─►│   Core 0     │     │   Core 1     ├──┼──►│ 8 Canaux RMT │
 │  BLE UART    │   │  │ (BT / Async) │     │ (Setup/Loop) │  │   │ 142x WS2815  │
 └──────────────┘   │  └──────┬───────┘     └──────┬───────┘  │   └──────────────┘
                    │         │                    │          │
 ┌──────────────┐   │         ▼                    ▼          │   ┌──────────────┐
 │ Capteurs ISR ├───┼─────────────────────────────────────────┼──►│ MOSFET / PWM │
 │ SW-WHL / BRK │   │        Machine à États & Télémétrie     │   │ Phares / Buz │
 └──────────────┘   └─────────────────────────────────────────┘   └──────────────┘
```

### Points Clés de l'Architecture
- **Multiplexage RMT Matériel** : Allocation directe des **8 canaux Remote Control (RMT)** de l'ESP32 pour piloter 8 lignes d'éclairage indépendantes (142 pixels WS2815 en ordre couleur `RGB`).
- **Pile BLE NimBLE-Arduino** : Empreinte mémoire minimale (RAM/Flash) et gestion ultra-rapide du service **Nordic UART Service (NUS)** avec filtrage matériel MAC strict par Whitelist.
- **Interruption Matérielle ISR (`SW-WHL`)** : Comptage d'impulsions de roue filtré par anti-rebond microsecondé (`WHEEL_MIN_DELTA_US = 160000 µs`), calculant la vitesse instantanée ($v = \frac{C}{\Delta t}$) et la distance parcourue avec une précision chirurgicale.
- **Gestion Énergétique Dynamique** : Plafonnement de la luminosité globale à **50 % à l'arrêt** (mode veille éco), avec rampe de montée progressive vers **100 % au roulage** (`ECO_RAMP_MS = 1800 ms`).

---

## 📌 Cartographie Matérielle & Brochage (GPIO)

> [!IMPORTANT]
> Les broches capteurs `GPIO 34, 35, 36, 39` de l'ESP32 sont des entrées seules (*Input Only*) sans résistances de tirage internes. L'installation de **résistances de pull-down physiques de 10 kΩ vers GND** (ou pull-up selon le câblage) est obligatoire pour garantir des états logiques francs au repos.

### 1. Canaux RMT & Segments Virtuels LED (WS2815 / RGB)

| Canal RMT | Broche GPIO | Ligne Physique | Segments Virtuels | Nombre de Pixels | Description & Rôle Visuel |
| :--- | :---: | :--- | :--- | :---: | :--- |
| **RMT CH0** | `GPIO 13` | `LIGNE-AV-L` | `GD-L` (0..6) <br> `FA-L` (7..24) | 25 px | Guidon Gauche (7 px) + Fourche AV Gauche (18 px). |
| **RMT CH1** | `GPIO 14` | `LIGNE-AV-R` | `GD-D` (0..6) <br> `FA-D` (7..24) | 25 px | Guidon Droit (7 px, indexé ext$\to$int) + Fourche AV Droite (18 px). |
| **RMT CH2** | `GPIO 22` | `HC-L` | `HC-L` (0..6) | 7 px | Gabarit latéral Haut Cadre Gauche. |
| **RMT CH3** | `GPIO 25` | `LIGNE-HCR-SYS` | `HC-R` (0..6) <br> `SYS` (7..12) | 13 px | Haut Cadre Droit (7 px) + **SYS** (6 px : 5 px Jauge Vitesse + 1 px Témoin). |
| **RMT CH4** | `GPIO 4` | `SCA` | `SCA` (0..3) | 4 px | Éclairage sous cadre avant / sol (Sol Blanc DRL). |
| **RMT CH5** | `GPIO 2` | `SEL` | `SEL` (0..9) | 10 px | Barre lumineuse Sous Selle (Feu Stop additionnel). |
| **RMT CH6** | `GPIO 32` | `LIGNE-AR-L` | `AR-L` (0..28) | 29 px | Chaîne Arrière Gauche (Descente + Sol + Tranche). |
| **RMT CH7** | `GPIO 33` | `LIGNE-AR-R` | `AR-R` (0..28) | 29 px | Chaîne Arrière Droite (Descente + Sol + Tranche). |

### 2. Sorties Haute Puissance PWM & Périphériques

| Fonction | Broche GPIO | Type de Signal | État au Démarrage | Rôle Matériel |
| :--- | :---: | :--- | :--- | :--- |
| **HP-M** | `GPIO 18` | PWM LEDC | 100 % Stable | Phare principal guidon (MOSFET 12V). Nécessite Pull-Down 10 kΩ. |
| **HP-C** | `GPIO 19` | PWM LEDC | 100 % Stable | Feu de croisement / Code fourche (MOSFET 12V). Nécessite Pull-Down 10 kΩ. |
| **BUZ** | `GPIO 21` | PWM LEDC | 100 % Stable | Buzzer passif sur PCB centrale (bips de confirmation & tonalités). |
| **EXT-12** | `GPIO 27` | TOR / Digital | Glitch Toléré | Port de charge 12V externe / Commande Sirène additionnelle. |
| **RL-PWR**| `GPIO 23` | Digital Out | High (Active) | Relais auto-maintien de l'alimentation (*Self-Latch*). |

### 3. Capteurs Système (Entrées)

| Capteur | Broche GPIO | Type d'Entrée | Configuration | Rôle & Traitement Logiciel |
| :--- | :---: | :--- | :--- | :--- |
| **SW-BRK** | `GPIO 39` | Digital In (VN) | Interruption / Reed NO | Capteur de frein. Déclenche feu stop & freinage d'urgence. |
| **SW-WHL** | `GPIO 35` | Interrupt ISR | Interruption FALLING / NO | Capteur RPM roue ($C = 2,196\text{ m}$). Calcul vitesse/distance. |
| **SW-VIB** | `GPIO 34` | Digital In | Entrée Seule / NC Billes | Capteur de vibration. Détecte les mouvements/secousses. |

> [!WARNING]
> **Broches de Strapping (Boot)** : La broche `GPIO 2` (`SEL`) est une broche de boot critique de l'ESP32. Si le ruban LED la tire au niveau HAUT lors du démarrage, l'ESP32 basculera en mode flashage. Un pull-down externe de 10 kΩ garantit un boot normal.

---

## 🕹️ Machine à États du Firmware

Le firmware s'articule autour d'un moteur d'états principal (`OperatingMode`) gérant la réactivité lumineuse et les modes d'utilisation :

```
                        ┌────────────────────────┐
                        │      MODE_NORMAL       │
                        │ (Lighting/Blinkers/Brake│
                        └──────────┬─────────────┘
                                   │
       ┌───────────────────────────┼───────────────────────────┐
       ▼                           ▼                           ▼
┌──────────────┐            ┌──────────────┐            ┌──────────────┐
│ MODE_PRESET  │            │ MODE_LAUNCH_ │            │ MODE_INHIBIT │
│ (P1,P2,P3,P4)│            │   CONTROL    │            │ (Stealth 0%) │
└──────────────┘            └──────────────┘            └──────────────┘
```

### 1. Mode Normal (`MODE_NORMAL`)
- **Phares (`L:OFF`, `L:LOW`, `L:HIGH`)** :
  - `L:OFF` : Phares coupés. Guidon `GD` et 1ère moitié des fourches `FA` éclairés en blanc neutre DRL.
  - `L:LOW` : Feu de croisement (`HP-C`) allumé. 2nde moitié des fourches `FA` et haut cadre `HC` en ambre/orange gabarit.
  - `L:HIGH` : Pleins phares (`HP-M` + `HP-C`) allumés. Éclairage du sol avant (`SCA`) actif en blanc pur.
- **Clignotants Séquentiels Mazda Style (`L:LEFT`, `L:RIGHT`)** :
  - Animation à cadence fixe (`BLINK_PERIOD_MS = 650 ms`) avec fondu dégressif inversé (*fade-out*).
  - Le côté opposé au clignotant conserve strictly sa fonction initiale.
  - **Auto-Cancel Adaptatif** : Désactivation automatique du clignotant dès réaccélération ($\Delta v \ge +10\text{ km/h}$ si $v_{\min} < 5\text{ km/h}$ ou $\Delta v \ge +5\text{ km/h}$ si $v_{\min} \ge 5\text{ km/h}$).
- **Freinage d'Urgence** :
  - Détection automatique d'une décélération brusque ($\ge 18\text{ km/h/s}$ depuis $v \ge 8\text{ km/h}$).
  - Clignotement stroboscopique rapide ($110\text{ ms}$) du feu stop arrière et du segment selle `SEL` pendant $2,5\text{ secondes}$.

### 2. Mode Inhibition (`L:INHIBIT`)
- Extinction immédiate et totale de l'ensemble des rubans et des phares (furtivité nocturne).
- Témoin système `SYS` : le tout dernier pixel clignote discrètement en rouge à faible intensité (`1/255`).

### 3. Presets Personnalisés (`C:P1` à `C:P4`)

<details>
<summary><b>🔍 Détail des Presets Thématiques (Cliquer pour dérouler)</b></summary>

- **Preset 1 (`C:P1`) — Cyberpunk** :
  - Animation de respiration (*breathing*) continue entre Vert (`#00F03C`) et Violet (`#AF00FF`).
  - Défilement symétrique alterné partant du centre de la selle (`SEL`) vers les extrémités.
- **Preset 2 (`C:P2`) — Tron Rouge & Point Fixe Physico-Temporel** :
  - Trait rouge lumineux de 4 pixels suivi d'une traînée dégradée vers le noir absolu sur 6 pixels.
  - Durée de transit $t = \frac{d}{v}$ recalculée dynamiquement à chaque impulsion de roue ($d = 1,50\text{ m}$) pour ancrer l'effet visuellement dans le décor par rapport au sol.
- **Preset 3 (`C:P3`) — Noël Réactif** :
  - Fond vert terne à 10 % d'intensité. Éclats lumineux saturés espacés de 3 pixels générés lors des secousses capteur (`SW-VIB` < 2/s) avec fondu décroissant sur 1 s.
- **Preset 4 (`C:P4`) — Stroboscope Blanc** :
  - Stroboscope blanc haute fréquence (~5 Hz) sur l'ensemble du châssis. Le segment `SYS` reste réservé à la vitesse.

> **Sortie de Preset** : La commande `C:N` interrompt immédiatement le preset actif et rétablit le Mode Normal.
</details>

### 4. Mode Launch Control (`C:LC`)
- **Sélection Target** : Choix de la vitesse cible (10, 20, 30 ou 40 km/h) par appuis courts sur le frein `SW-BRK` (affiché sur les 4 premiers pixels de `SYS`).
- **Armement & Départ** : Maintien du frein 1 s (validation `SYS` vert), 1er relâchement (prêt), 2e relâchement (départ du chrono et animation *Hyper-Vitesse* en défilement blanc vers l'arrière).
- **Résultat** : Dès la vitesse cible atteinte, envoi du temps écoulé au format `speed:X.Xs\n` pendant 5 secondes, puis retour automatique au Mode Normal après arrêt complet du vélo.

### 5. Raccourci Matériel de Déverrouillage
- **Séquence** : `<2x Appuis Frein>` $\to$ `<4x Tours Roue>` $\to$ `<3x Appuis Frein>` en moins de **10 secondes**.
- **Effet** : Force le déverrouillage permanent du système et illumine l'intégralité du vélo en **Vert fixe pendant 5 secondes** (prioritaire sur `L:INHIBIT`).

---

## 📡 Protocole de Communication Série / BLE UART

Le protocole repose sur des trames au format texte UTF-8 clôturées par un saut de ligne obligatoire `\n`.

### 1. Commandes Entrantes (App / USB ➔ ESP32)

| Commande TX | Action & Description | Réponse RX Associée |
| :--- | :--- | :--- |
| `L:OFF\n` | Éteint l'éclairage principal (mode feux de jour DRL). | `light:false\n` |
| `L:LOW\n` | Feux de croisement (Code `HP-C` actif). | `light:true\n` |
| `L:HIGH\n` | Pleins phares (`HP-M` + `HP-C` + Sol `SCA` blanc). | `light:true\n` |
| `L:INHIBIT\n` | Inhibition totale furtive. | `inhibit:true\n` |
| `L:LEFT\n` | Enclenche le clignotant gauche. | `bl:l\n` |
| `L:RIGHT\n` | Enclenche le clignotant droit. | `bl:r\n` |
| `L:STOP\n` | Arrête le clignotant actif. | `bl:false\n` |
| `C:COL:RRGGBB\n` | Applique une couleur hexadécimale personnalisée. | `col:ok\n` |
| `C:BRI:0..255\n` | Règle l'intensité lumineuse globale. | `bri:ok\n` |
| `C:P1\n` .. `C:P4\n` | Active l'un des presets thématiques (1 à 4). | `preset:N\n` |
| `C:N\n` | Quitte le preset actif et revient au Mode Normal. | `mode:normal\n` |
| `C:LC\n` | Initie le mode Launch Control. | `mode:lc\n` |
| `S:LOCK\n` / `S:UNLOCK\n` | Verrouille / Déverrouille les accès. | `lock:true\n` / `lock:false\n` |
| `Clo:timestamp\n` | Synchronise l'horloge interne de l'ESP32. | `clock:ok\n` |

### 2. Télémétrie en Temps Réel (ESP32 ➔ App / USB)

```text
speed:24.5\n         --> Vitesse instantanée calculée en km/h (émet toutes les 2 s)
distance:12.80\n     --> Distance totale odométrique en km
break:true\n         --> Événement temps réel d'appui sur le frein SW-BRK
break:false\n        --> Événement temps réel de relâchement du frein
```

<details>
<summary><b>🔒 Whitelist Matérielle NimBLE (Cliquer pour dérouler)</b></summary>

Le contrôleur BLE valide l'adresse MAC du périphérique client dès la poignée de main Bluetooth. Les adresses autorisées sont déclarées dans la liste blanche statique :

```cpp
static const char* WHITELIST_MACS[] = {
  "94:E1:29:D3:4A:FD",
  "CC:DB:A7:4A:CB:6E"
};
```
Toute tentative de connexion depuis un appareil non répertorié est immédiatement rejetée au niveau de la pile `NimBLEServerCallbacks::onConnect()`.
</details>

---

## 📦 Compilation & Flashage

### Dépendances Requises
- **Arduino IDE 2.x** ou **PlatformIO** (VS Code).
- **ESP32 Board Package** v3.x.x.
- Bibliothèques C++ :
  - `FastLED` (v3.6.0+)
  - `NimBLE-Arduino` (v1.4.0+)

### Checklist de Flashage

- Sélectionner le type de carte : `ESP32 Dev Module`.
- Partition Scheme : `Huge APP (3MB No OTA/1MB SPIFFS)`.
- CPU Frequency : `240MHz (WiFi/BT)`.
- Vitesse du port série : `115200 baud`.

---

## 📄 Licence

Ce projet est distribué sous licence **MIT**. Vous êtes libre de le réutiliser, modifier et distribuer pour vos propres projets de véhicules open-hardware.
