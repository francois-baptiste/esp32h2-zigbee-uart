# esp32h2-zigbee-uart

Firmware ESP-IDF pour **ESP32-H2 SuperMini** : la carte rejoint un réseau **Zigbee 3.0**, reçoit les mesures de température (cluster ZCL `0x0402`, *Temperature Measurement*) de capteurs liés (binding) et les retransmet en **UART, une ligne JSON par mesure**, vers un **Heltec WiFi LoRa 32 V3** (ESP32-S3) qui exécute OpenFrisquetVisio.

```
 Capteurs Zigbee ──(rapports 0x0402)──► ESP32-H2 SuperMini ──UART1 115200──► Heltec V3 (OpenFrisquetVisio)
                                         {"temp":20.5,"unit":"C"}\n
```

## Matériel et brochage

| Fonction             | ESP32-H2 SuperMini | Heltec WiFi LoRa 32 V3                 |
|----------------------|--------------------|----------------------------------------|
| UART1 TX (H2 → S3)   | **GPIO24**         | broche RX d'un UART libre du Heltec    |
| UART1 RX (S3 → H2)   | **GPIO23**         | broche TX du même UART                 |
| Masse                | GND                | GND (**masse commune obligatoire**)    |
| Alimentation / flash | USB-C              | —                                      |

- Niveaux logiques en 3,3 V des deux côtés : liaison directe, sans adaptateur.
- Les broches du Heltec dépendent de ce qu'OpenFrisquetVisio utilise déjà (radio LoRa, écran OLED, etc.). Choisis deux GPIO libres et déclare-les dans `Serial1.begin(...)` (voir l'exemple plus bas).
- La console de logs de l'H2 passe par l'**USB-C** (USB-Serial-JTAG), donc aucun log applicatif ne sort sur GPIO23/24.
- ⚠️ À chaque reset, la **ROM** de l'ESP32-H2 émet quelques lignes de boot (`ESP-ROM:esp32h2-...`) sur GPIO24 à 115200 bauds, car ce sont les broches UART0 par défaut. Côté Heltec, **ignore toute ligne qui ne commence pas par `{`**.

## Protocole série

UART 115200 bauds, 8N1, sans contrôle de flux. Texte ASCII, **un objet JSON par ligne**, terminé par `\n`. Les `\r` reçus sont ignorés.

### H2 → Heltec : mesures

```json
{"temp":20.5,"unit":"C"}
```

- `temp` : nombre décimal en °C, avec la résolution du capteur (0,01 °C max), par ex. `21.34`, `-0.5`, `20.0`.
- Une ligne est émise à chaque rapport d'attribut ou réponse de lecture `MeasuredValue` reçue, quel que soit le capteur.
- Les valeurs invalides (`0x8000`) ne sont pas transmises.
- Option `CONFIG_APP_JSON_INCLUDE_SOURCE` (désactivée par défaut) pour identifier le capteur :
  `{"temp":20.5,"unit":"C","src":"0x1A2B","ep":1}`

Le H2 n'émet aucune autre ligne spontanée : seules les mesures, et les réponses aux commandes ci-dessous.

### Heltec → H2 : commandes (optionnelles)

| Commande envoyée                 | Réponse                                                                                     |
|----------------------------------|---------------------------------------------------------------------------------------------|
| `{"cmd":"status"}`               | `{"status":"joined","role":"router","pan":"0x1A2B","ch":15,"addr":"0x4F21"}` ou `{"status":"searching","role":"router"}` |
| `{"cmd":"factory_reset"}`        | `{"status":"factory_reset"}`, puis l'H2 quitte le réseau, efface ses données Zigbee et redémarre en appairage |
| autre                            | `{"error":"unknown_cmd"}`                                                                   |

Lignes de 127 caractères maximum ; une ligne plus longue est ignorée.

### Exemple côté Heltec (Arduino / ESP32-S3)

```cpp
// Remplace RX_PIN / TX_PIN par deux GPIO libres du Heltec V3.
constexpr int RX_PIN = /* GPIO relié au GPIO24 du H2 */ 0;
constexpr int TX_PIN = /* GPIO relié au GPIO23 du H2 */ 0;

void setup() {
  Serial1.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN);
}

void loop() {
  if (Serial1.available()) {
    String line = Serial1.readStringUntil('\n');
    line.trim();
    if (!line.startsWith("{")) return;          // ignore le boot ROM de l'H2
    // ArduinoJson : JsonDocument doc; deserializeJson(doc, line);
    // if (doc["temp"].is<float>()) { float t = doc["temp"]; ... }
  }
}
```

## Comportement Zigbee

- **Rôle** : Router par défaut (alimenté en USB, il étend le maillage). Variante End Device disponible (voir *Build*).
- **Endpoint 1**, profil HA, device ID `0x0302` (Temperature Sensor) :
  - `0x0000` Basic (serveur) : fabricant `DIY`, modèle `H2-TEMP-UART` ;
  - `0x0003` Identify (serveur) ;
  - `0x0402` Temperature Measurement **client** : cible des bindings, reçoit les rapports des capteurs ;
  - `0x0402` Temperature Measurement **serveur** : recopie la dernière valeur reçue, lisible ou reportable par le coordinateur.
- **Appairage** : au premier démarrage (ou après `factory_reset`), l'H2 cherche un réseau ouvert sur les canaux 11 à 26 et réessaie toutes les 5 s. Il suffit d'ouvrir le *permit join* sur le coordinateur (Zigbee2MQTT, ZHA, deCONZ…).
- **Binding automatique** (`CONFIG_APP_AUTO_BIND`, activé par défaut) :
  1. après l'entrée dans le réseau (et à chaque reboot), un `Match_Desc` est diffusé pour trouver les serveurs `0x0402` ;
  2. à chaque *Device Announce* (un capteur qui (ré)entre dans le réseau), le `Match_Desc` est envoyé à ce capteur ;
  3. pour chaque capteur trouvé : `IEEE_addr_req` → `Bind_req` (capteur `0x0402` → H2 endpoint 1) → *Configure Reporting* (min 10 s, max 300 s, Δ 0,10 °C) → lecture immédiate de la valeur.
- **Binding manuel**, recommandé pour les capteurs sur pile déjà appairés, car ils dorment et ne répondent pas aux requêtes diffusées : depuis le coordinateur, lie le cluster `msTemperatureMeasurement` (0x0402) du capteur vers l'endpoint 1 de l'H2. Dans Zigbee2MQTT : *capteur → Bind → destination « H2-TEMP-UART », endpoint 1 → cluster Temperature*. Tu peux aussi réveiller le capteur (appui sur son bouton) pour qu'il émette un *Device Announce*.

Les intervalles et le seuil de reporting se règlent dans `idf.py menuconfig` → *H2 Zigbee -> UART bridge*.

## Build et flash

Prérequis : [ESP-IDF v5.5.x](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32h2/get-started/linux-macos-setup.html) (testé avec **v5.5.6**). Les composants `espressif/esp-zigbee-lib` et `espressif/esp-zboss-lib` (`~1.6.9`) sont téléchargés automatiquement par l'IDF Component Manager ; les versions exactes sont figées dans `dependencies.lock`.

```bash
. ~/esp/esp-idf/export.sh
idf.py set-target esp32h2          # une seule fois
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

La SuperMini apparaît comme `/dev/ttyACM0` (Espressif USB JTAG/serial, `303a:1001`). Sous Linux, l'utilisateur doit appartenir au groupe `dialout`.

### Variante End Device

```bash
idf.py -B build-zed -D SDKCONFIG=build-zed/sdkconfig \
       -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.zed" build
idf.py -B build-zed -D SDKCONFIG=build-zed/sdkconfig -p /dev/ttyACM0 flash
```

### Si le flash échoue (port introuvable, « Failed to connect »)

Passe la carte en mode bootloader :
1. maintiens **BOOT** enfoncé ;
2. appuie puis relâche **RESET** ;
3. relâche **BOOT** ;
4. relance `idf.py -p /dev/ttyACM0 flash`, puis appuie sur **RESET** une fois le flash terminé.

Pour repartir de zéro (efface aussi l'appairage Zigbee) : `idf.py -p /dev/ttyACM0 erase-flash flash`.

## Arborescence

```
├── CMakeLists.txt            projet ESP-IDF
├── partitions.csv            nvs, phy, app 1,75 Mo, zb_storage, zb_fct
├── sdkconfig.defaults        cible esp32h2, Zigbee Router, console USB
├── sdkconfig.defaults.zed    surcharge End Device
├── dependencies.lock         versions figées des composants Zigbee
└── main/
    ├── app_main.c            pile Zigbee, cluster 0x0402, binding, rapports
    ├── uart_link.c / .h      UART1 : émission JSON, réception des commandes
    ├── Kconfig.projbuild     options (broches, débit, reporting, auto-bind)
    └── idf_component.yml     dépendances esp-zigbee-lib / esp-zboss-lib
```
