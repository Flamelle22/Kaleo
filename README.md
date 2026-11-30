# Bikonect — Application Mobile Flutter & Cockpit Connecté

<div align="center">

# 🚲 Bikonect — Application Mobile Flutter & Cockpit Connecté

<b>Interface de contrôle cockpit haut de gamme, télémétrie temps réel et sécurité embarquée pour vélo connecté.</b>

</div>

---

> [!NOTE]
> **Bikonect Mobile** est une application Flutter native conçue pour piloter et surveiller l'ensemble des fonctions électroniques d'un vélo connecté via un microcontrôleur embarqué (ESP32). Le présent dépôt héberge **exclusivement l'application mobile Flutter**. Le matériel vélo intervient uniquement en tant que périphérique récepteur et émetteur de trames séries délimitées par `\n`.

---

## 💡 Concept & Philosophie

L'application **Bikonect** transforme un smartphone Android en un **cockpit de pilotage immersif et épuré**. Développée sous Flutter, elle met l'accent sur la lisibilité en conduite, la réactivité ultra-basse latence en Bluetooth et la sécurité active du cycliste.

### Pourquoi Bikonect ?
* **Visibilité Maximale en Conduite** : Un design sombre monochrome (`#000000` / `#FFFFFF`) à haut contraste, éliminant les reflets et préservant l'autonomie sur écran OLED.
* **Ergonomie Cockpit Adaptative** : Passage automatique en mode paysage immersif lors du basculement sur le Dashboard route.
* **Protocole Série Universel** : Communication transparente avec le microcontrôleur vélo à l'aide de trames textuelles délimitées par `\n`.
* **Dispositif de Sécurité Intelligent** : Escalade d'assistance manuelle et surveillance de télémétrie basée sur l'écartement de vitesse GPS / roue.

---

## 📱 Architecture et Design Système

L'application s'articule autour de **5 sections principales**, orchestrées pour un accès fluide du bout des doigts.

```
┌────────────────────────────────────────────────────────────────────────┐
│                        BIKONECT FLUTTER APP                            │
├──────────────┬──────────────────┬───────────────┬──────────────────────┤
│ 🏠 Accueil   │ 🖥️ Dashboard     │ 🎛️ Studio     │ ⚙️ Personnalisation │
│  (Portrait)  │  (Paysage Forcé) │  (Launchpad)  │   & Dev Tools        │
└──────────────┴──────────────────┴───────────────┴──────────────────────┘
```

> [!TIP]
> **Styles Visuels Interchangeables** : L'application propose deux rendus graphiques globaux :
> 1. **High Contrast** : Structure géométrique pure à contours nets et sélecteur de couleur d'accentuation.
> 2. **Modern (Dark Smoked Glass)** : Effet verre poli sombre (*frosted glass*) avec micro-bordure translucide de 1 px et flou d'arrière-plan.

---

### 1. 🏠 Écran d'Accueil (`Home` — Mode Portrait)

L'écran principal de contrôle au repos et de préparation du vélo :

* **En-tête Minimaliste Unifié** :
  * Statut de connexion Bluetooth sous forme d'icône dynamique (en haut à gauche).
  * Statut de verrouillage global du vélo sous forme d'icône cadenas (en haut à droite).
* **Visuel Interactif du Vélo & Nuage *Dark Matter*** :
  * Illustration géométrique vectorielle du vélo, réagissant en temps réel aux retours d'état de feux et de freins.
  * **Nuage de particules *Dark Matter*** en arrière-plan : particule lente et compacte au repos déconnecté, s'animant en sphère 3D tournoyante lors de la connexion Bluetooth.
  * Tap simple sur le vélo pour ouvrir le **Dashboard** ; appui long réservé à l'écran de veille.
* **Panneau de Proximité RSSI** :
  * Affiche la valeur RSSI directe et une estimation de distance approximative sous le vélo, même hors connexion active.
* **Toggle Central de Verrouillage** :
  * Bouton transversal unique `TAP TO UNLOCK` / `TAP TO LOCK` occupant les 2/4 centraux.
  * Un appui maintenu de 2 secondes affiche temporairement les deux boutons séparés `LOCK` / `UNLOCK` pendant 2 secondes en cas de besoin spécifique.
* **Barre Flottante des Presets** :
  * Alignée au-dessus de la navigation inférieure : 4 boutons de presets textuels sans cadres, fondus sur un dégradé linéaire allant vers la transparence.

---

### 2. 🖥️ Dashboard (`Cockpit Route` — Mode Paysage Immersif)

> [!IMPORTANT]
> L'écran **Dashboard** bascule automatiquement le smartphone en mode **Paysage Plein Écran (Landscape)** avec verrouillage d'orientation gauche/droite.

```
┌─────────────────────────────────────────────────────────────────────────────────┐
│ [18:42:05]                      MAP ARRIÈRE-PLAN                               │
│                                (Routes en Blanc)                                │
│ 42.5 km/h  12.4 km                                                             │
│                                                                                 │
│                                                     [CODE]   [PHARES]   [ ◄ ]   │
│ [ 🎵 Track Media ]    ( 🟢 HALO CLIGNO )            [OFF]    [INHIBE]   [ ■ ]   │
│                       ( 🔴 HALO FREIN  )                                [ ► ]   │
└─────────────────────────────────────────────────────────────────────────────────┘
```

* **Cartographie Immersive Plein Écran (Google Maps Custom)** :
  * Fond de carte stylisé en JSON personnalisé : routes tracées en blanc pur, zones de relief en gris sombre, aucun marqueur commercial ou bruit visuel.
  * Flèche de géolocalisation centrée avec un angle d'inclinaison (*tilt*) immersif.
* **HUD Télémétrie Tranche Gauche** :
  * **Vitesse Instantanée** : Affichage géant en haut à gauche.
  * **Odomètre & Horloge** : Affichés côte à côte juste en dessous.
  * **Lecteur Média Système** : Widget multimédia intégré en bas à gauche.
* **Halos Lumineux Périphériques** :
  * **Clignotants** : Halos latéraux verts fluides avec effet *fade-in / fade-out* doux sur le bord gauche (`bl:l`) ou droit (`bl:r`).
  * **Freinage** : Halo radial rouge éclatant en bas de l'écran avec transition douce lors du freinage physique (`break:true`).
* **Colonne Éclairage & Signalisation** :
  * Mode Code (`L:LOW`), Pleins Phares (`L:HIGH`), Éteint (`L:OFF`), Inhibition totale (`L:INHIBIT`).
  * Clignotants : Flèche Gauche (`L:LEFT`), Bouton Arrêt (`L:STOP`), Flèche Droite (`L:RIGHT`).

---

### 3. 🎛️ Studio (`Launchpad 3x7 & Audio`)

L'espace de contrôle musical et d'effets visuels avancés :

* **Launchpad de Commandes 3x7** :
  * Grille interactive de 21 boutons raccourcis.
  * **Mode Édition (Icône engrenage en haut à droite)** : Transforme chaque bouton en champ de saisie textuel pour affecter n'importe quelle commande shell à la volée.
* **Sliders de Couleur & Luminosité** :
  * Slider continu `FULL BIKE COLOR` (émission continue du flux `C:COL:RRGGBB\n`).
  * Slider continu `FULL BIKE BRIGHTNESS` (émission du flux `C:BRI:0..255\n`).

---

### 4. ⚙️ Personnalisation (`Styles & Assistance`)

* **Sélecteur de Style & Thème Global** :
  * Choix du style d'interface : *High Contrast* (avec sélecteur de couleur d'accentuation) ou *Modern* (*Dark Smoked Frosted Glass*).
  * Thèmes de couleurs : *Dark Pitch Black*, *Dark Cinnamon*, *Light*, *Light Cinnamon*, *Tron*.
* **Configuration des Contacts de Sécurité** :
  * 3 numéros d'urgence préenregistrés.
  * Sélecteur de temporisation pour désactiver temporairement les appels automatiques (les appels manuels restent toujours actifs).
  * Slider de sensibilité de la détection automatique.
* **Rebindings par Catégorie** :
  * Éditeur de commandes pour l'ensemble des boutons de l'application.

---

### 5. 💻 Dev Tools (`Terminal & Port Série`)

* **Configuration Bluetooth GATT** : Saisie de l'adresse MAC de l'ESP32 avec bouton `UPDATE` et switch `AUTO CONNECT`.
* **Terminal Port Série TX/RX** :
  * Historique d'échanges défilant en temps réel, distinguant les envois (TX) et réceptions (RX).
  * Champ de saisie brute avec **ajout automatique du `\n`** lors de l'envoi.

---

## ⚡ Protocole de Communication Série / BLE

> [!CAUTION]
> **Règle d'or du protocole** : Toutes les trames échangées entre l'application mobile et le vélo doivent impérativement se terminer par le délimiteur `\n`. L'application gère l'ajout automatique de `\n` sur chaque commande émise.

### 📤 Commandes Émises (App ➔ ESP32)

| Catégorie | Commande Shell TX | Description & Action sur le Vélo |
| :--- | :--- | :--- |
| **Sécurité (`S:`)** | `S:LOCK\n` | Verrouille le vélo et arme l'alarme antivol. |
| | `S:UNLOCK\n` | Déverrouille le vélo et restaure l'éclairage standard. |
| | `S:TOGLOCK\n` | Bascule l'état de verrouillage (Toggle). |
| | `S:ARM_ON\n` | Déclenche la sirène d'alarme sonore. |
| | `S:ARM_OFF\n` | Coupe la sirène d'alarme. |
| **Lumière (`L:`)** | `L:OFF\n` | Éteint l'éclairage principal. |
| | `L:LOW\n` | Active les feux de croisement (Code). |
| | `L:HIGH\n` | Active les pleins phares + projecteur de sol. |
| | `L:INHIBIT\n` | Mode furtif / inhibition totale (extinction totale, stop coupé). |
| | `L:LEFT\n` | Enclenche le clignotant gauche (cadence 650 ms, style Mazda). |
| | `L:RIGHT\n` | Enclenche le clignotant droit. |
| | `L:STOP\n` | Désactive les clignotants. |
| **Custom (`C:`)** | `C:COL:RRGGBB\n` | Définit la couleur RVB globale en hexadécimal (ex: `C:COL:FF0055\n`). |
| | `C:BRI:VAL\n` | Ajuste la luminosité globale (0 à 255, ex: `C:BRI:200\n`). |
| | `C:P1\n` à `C:P4\n` | Exécute les Presets thématiques 1 à 4 (*Cyberpunk*, *Tron*, *Noël*, *Stroboscope*). |
| | `C:N\n` | Quitte le preset actif et revient au Mode Normal. |
| | `C:LC\n` | Enclenche le mode *Launch Control* (chronomètre 0-40 km/h). |
| **Musique (`M:`)** | `A\n`, `a\n`, `B\n`, `b\n`, `C\n`, `c\n` | Déclencheurs de battements rythmiques (Bass/Mid/High). |
| **Horloge (`Clo:`)** | `Clo:<timestamp>\n` | Synchronise l'horodatage Unix du téléphone vers le vélo. |

---

### 📥 Données Reçues en Arrière-Plan (ESP32 ➔ App)

| Clé / Trame RX | Type | Effet dans l'Application Mobile |
| :--- | :--- | :--- |
| `speed:<valeur>\n` | Float | Actualise la vitesse instantanée sur le Dashboard (km/h). |
| `distance:<valeur>\n` | Float | Actualise le compteur kilométrique total (km). |
| `lock:true\n` / `lock:false\n` | Bool | Synchronise le cadenas et le bouton toggle de verrouillage. |
| `light:true\n` / `light:false\n` | Bool | Met à jour l'indicateur visuel des phares. |
| `break:true\n` / `break:false\n` | Bool | Active / désactive l'animation du feu stop et le halo rouge du Dashboard. |
| `bl:l\n` / `bl:r\n` / `bl:false\n` | String | Active / désactive les halos clignotants verts latéraux. |
| `lastalarme:<valeur>\n` | String | Affiche le temps écoulé depuis la dernière alerte dans les réglages. |
| `typealarme:<vib/break/whe>\n` | String | Affiche la cause d'origine de la dernière alerte antivol. |

---

<details>
<summary><b>🔍 Exemple de Code : Parsing Ligne par Ligne du Flux BLE en Dart</b></summary>

```dart
// Service de parsing du flux série Bluetooth sous Flutter
void parseBleIncomingStream(String rawChunk) {
  _buffer += rawChunk;
  
  while (_buffer.contains('\n')) {
    int newlineIndex = _buffer.indexOf('\n');
    String line = _buffer.substring(0, newlineIndex).replaceAll('\r', '').trim();
    _buffer = _buffer.substring(newlineIndex + 1);
    
    if (line.isEmpty) continue;
    
    // Log dans le terminal Dev
    devLogStream.add('RX ◄── $line');
    
    // Parsing des clés du protocole
    if (line.startsWith('speed:')) {
      double speed = double.tryParse(line.substring(6)) ?? 0.0;
      speedNotifier.value = speed;
    } else if (line.startsWith('distance:')) {
      double dist = double.tryParse(line.substring(9)) ?? 0.0;
      distanceNotifier.value = dist;
    } else if (line == 'lock:true') {
      isLockedNotifier.value = true;
    } else if (line == 'lock:false') {
      isLockedNotifier.value = false;
    } else if (line == 'break:true') {
      isBrakingNotifier.value = true;
    } else if (line == 'break:false') {
      isBrakingNotifier.value = false;
    }
  }
}
```
</details>

---

## 🚨 Dispositif d'Assistance & Sécurité

> [!WARNING]
> L'application intègre un protocole de protection active du cycliste à double niveau :

1. **Procédure d'Assistance Manuelle (Bouton STOP du Dashboard)** :
   * Appui maintenu de <kbd>2 secondes</kbd> sur `STOP` ➔ Le bouton devient rouge `EMERGENCY`.
   * Appui maintenu supplémentaire de <kbd>2 secondes</kbd> ➔ Ouverture d'un écran plein écran rouge listant les 3 numéros préenregistrés.
   * Clic direct sur les numéros 1 et 2 ; appui long de 2 s requis pour le numéro 3.

2. **Détection d'Écartement & Décélération** :
   * Comparaison en temps réel de la vitesse GPS du smartphone ($> 10 \text{ km/h}$) et de la vitesse transmise par la roue du vélo.
   * En cas de chute brutale de la vitesse GPS par rapport à la roue :
     * Déclenchement d'un **compte à rebours visuel et sonore de 5 secondes**.
     * Si l'utilisateur n'annule pas manuellement avant la fin des 5 secondes, l'application lance automatiquement l'appel téléphonique vers le **1er numéro préenregistré**.

---

## 🚀 Installation & Démarrage Rapide

### Prérequis
* Flutter SDK `>= 3.19.0`
* Dart SDK `>= 3.3.0`
* Android Studio / VS Code avec extension Flutter.
* Smartphone Android fonctionnant sous **Android 5.0 (API 21) ou plus récent** avec Bluetooth activé.

### Étapes de Compilation

1. **Cloner le dépôt Git** :
   ```bash
   git clone <url-du-depot-bikonect-flutter>
   cd bikonect-flutter
   ```

2. **Installer les dépendances Flutter** :
   ```bash
   flutter pub get
   ```

3. **Brancher votre smartphone Android en USB (mode Débogage ADB)** et vérifier la détection :
   ```bash
   flutter devices
   ```

4. **Lancer l'application en mode Release** :
   ```bash
   flutter run --release
   ```

---

## 📋 Feuille de Route (Roadmap)

- [x] Architecture 3 onglets principaux + écran Dashboard Paysage Immersif.
- [x] Protocole de communication série BLE complet avec délimiteur `\n`.
- [x] Thèmes graphiques interchangeables (*High Contrast*, *Modern Dark Smoked Glass*, *Tron*).
- [x] Intégration de la carte vectorielle Google Maps plein écran avec calque de routes blanches.
- [x] Studio Launchpad 3x7 éditable avec sauvegarde locale des commandes.
- [x] Dispositif d'assistance manuel (escalade 2s + 2s) et détection automatique.
- [ ] Prise en charge d'un écran de veille personnalisé lors du maintien sur l'icône vélo.
- [ ] Synchronisation des parcours GPX et exportation Strava.

---

## 📄 Licence

Ce projet est distribué sous licence **MIT**. Vous êtes libre de réutiliser, modifier et distribuer le code selon vos besoins.
