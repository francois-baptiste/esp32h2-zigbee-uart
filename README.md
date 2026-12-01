# esp32h2-zigbee-uart

Firmware ESP-IDF pour **ESP32-H2 SuperMini** : la carte est le **coordinateur Zigbee 3.0 autonome** de son propre réseau. Les sondes de température s'appairent directement sur l'H2, sans LiXee-Box ni autre passerelle. L'H2 reçoit leurs mesures (cluster ZCL `0x0402`, *Temperature Measurement*) et les retransmet en **UART, une ligne JSON par mesure**, vers un **Heltec WiFi LoRa 32 V3** (ESP32-S3) qui exécute OpenFrisquetVisio.

```
 Sondes Zigbee ──(rapports 0x0402)──► ESP32-H2 SuperMini ──UART1 115200──► Heltec V3 (OpenFrisquetVisio)
                                      Coordinateur (PAN propre)
                                      {"temp":20.5,"unit":"C"}\n
```

Le rôle reste modifiable : **Router** pour rejoindre un réseau existant (LiXee-Box, Zigbee2MQTT, ZHA…) ou **End Device** (voir [Changer de rôle](#changer-de-rôle)).

## Matériel et brochage

| Fonction             | ESP32-H2 SuperMini | Heltec WiFi LoRa 32 V3                 |
|----------------------|--------------------|----------------------------------------|
| UART1 TX (H2 → S3)   | **GPIO24**         | broche RX d'un UART libre du Heltec    |
| UART1 RX (S3 → H2)   | **GPIO23**         | broche TX du même UART                 |
| Masse                | GND                | GND (**masse commune obligatoire**)    |
| Bouton BOOT          | GPIO9 (intégré)    | —                                      |
| Alimentation / flash | USB-C              | —                                      |

- Niveaux logiques en 3,3 V des deux côtés : liaison directe, sans adaptateur.
- Les broches du Heltec dépendent de ce qu'OpenFrisquetVisio utilise déjà (radio LoRa, OLED…). Choisis deux GPIO libres et déclare-les dans `Serial1.begin(...)` (voir l'exemple plus bas).
- La console de logs de l'H2 passe par l'**USB-C** (USB-Serial-JTAG) : aucun log applicatif ne sort sur GPIO23/24.
- ⚠️ À chaque reset, la **ROM** de l'ESP32-H2 émet quelques lignes de boot (`ESP-ROM:esp32h2-...`) sur GPIO24, à 115200 bauds. Côté Heltec, **ignore toute ligne qui ne commence pas par `{`**. Dans l'autre sens, l'H2 ignore lui aussi toute ligne reçue qui ne commence pas par `{`.

## Mode coordinateur autonome

Au **premier démarrage**, ou après un `factory_reset`, l'H2 :
1. tire une **clé réseau aléatoire** de 128 bits (jamais la clé par défaut) ;
2. **forme un réseau** : scan d'énergie sur les canaux 11 à 26, PAN ID et PAN ID étendu choisis automatiquement. L'H2 en est le coordinateur et le Trust Center, à l'adresse `0x0000` ;
3. **ouvre le permit-join** pendant 180 s.

Aux démarrages suivants, il reprend le **même réseau** (clé, canal et appareils conservés dans `zb_storage`) et rouvre le permit-join 180 s. Les sondes déjà appairées n'ont rien à refaire.

Le permit-join peut aussi être ouvert à tout moment :
- par un **appui court sur BOOT** (180 s) ;
- par la commande UART `{"cmd":"permit_join"}`, ou `{"cmd":"permit_join","duration":60}`. `0` ferme le réseau.

Un **appui long de 10 s sur BOOT** fait un *factory reset* : l'H2 oublie le réseau et en forme un nouveau. Toutes les sondes devront alors être réappairées.

> Le canal choisi au premier démarrage s'affiche dans les logs (`Network up (coordinator): PAN 0x…, channel …`). Pour le fixer (par ex. 15, 20 ou 25, loin du Wi-Fi), règle *Channel* dans `idf.py menuconfig`, puis fais un `factory_reset`.

### Appairer une sonde de température

1. Ouvre le permit-join : redémarre l'H2, ou fais un appui court sur BOOT, ou envoie `{"cmd":"permit_join"}`. Les logs affichent `Network 0x…. OPEN for joining (180 s)`.
2. Mets la sonde en mode appairage, en suivant sa notice (en général, appui long sur son bouton jusqu'au clignotement). Si elle était appairée à la LiXee-Box, elle doit d'abord la quitter : le reset de la sonde suffit.
3. L'H2 fait alors automatiquement, ce qui apparaît dans les logs :
   - `Device 0x…. authorized` puis `Device announce 0x….` ;
   - `Found 0x0402 server at 0x…./1, binding...` : *Match_Desc* sur le cluster `0x0402` ;
   - `Bound sensor 0x…./1 (0x0402) to endpoint 1` : binding sonde → H2 endpoint 1 ;
   - *Configure Reporting* : min 10 s, max 300 s, Δ 0,10 °C ;
   - lecture immédiate de la température, puis une ligne `{"temp":…}` sur l'UART.
4. Garde la sonde **près de l'H2 et réveillée** pendant ces quelques secondes (appuie brièvement sur son bouton si besoin). Les sondes sur pile dorment vite et peuvent rater le binding. Dans ce cas, refais l'appairage.

Les sondes qui envoient d'office leurs rapports au coordinateur (endpoint 1) sont aussi prises en compte, même sans binding.

> Compatibilité : les sondes qui respectent le standard ZCL (`0x0402` avec *Configure Reporting*, par ex. Sonoff SNZB-02, la plupart des Tuya, Philips/Hue…) fonctionnent directement. Certaines sondes Xiaomi/Aqara ont des comportements propriétaires (rapports spécifiques, tendance à quitter un réseau qu'elles « n'aiment pas ») : à tester au cas par cas.

## Protocole série

UART 115200 bauds, 8N1, sans contrôle de flux. Texte ASCII, **un objet JSON par ligne**, terminé par `\n`. Les `\r` sont ignorés.

### H2 → Heltec : mesures

```json
{"temp":20.5,"unit":"C"}
```

- `temp` : nombre décimal en °C, avec la résolution de la sonde (0,01 °C max), par ex. `21.34`, `-0.5`, `20.0`.
- Une ligne est émise à chaque rapport d'attribut ou réponse de lecture `MeasuredValue` reçue, quelle que soit la sonde.
- Les valeurs invalides (`0x8000`) ne sont pas transmises.
- Option `CONFIG_APP_JSON_INCLUDE_SOURCE` (désactivée par défaut) pour distinguer plusieurs sondes :
  `{"temp":20.5,"unit":"C","src":"0x1A2B","ep":1}`

L'H2 n'émet **aucune autre ligne spontanée** : seulement les mesures, et les réponses aux commandes.

### Heltec → H2 : commandes

Les lignes qui ne commencent pas par `{` sont ignorées sans réponse (bannière de boot, bruit). Les espaces autour de `:` sont tolérés. Lignes de 127 caractères maximum.

| Commande                                    | Réponse                                                                                                  |
|---------------------------------------------|----------------------------------------------------------------------------------------------------------|
| `{"cmd":"status"}`                          | `{"status":"joined","role":"coordinator","pan":"0xA818","ch":15,"addr":"0x0000","permit_join":142}`. `permit_join` = secondes restantes (0 = fermé). Avant la formation : `{"status":"forming","role":"coordinator"}` (en Router : `"searching"`) |
| `{"cmd":"permit_join"}`                     | `{"status":"permit_join","duration":180}`                                                                |
| `{"cmd":"permit_join","duration":N}`        | `{"status":"permit_join","duration":N}`, N borné à 0–254, `0` ferme le réseau                          |
| `{"cmd":"factory_reset"}`                   | `{"status":"factory_reset"}`, puis effacement du réseau, redémarrage et formation d'un nouveau réseau  |
| commande inconnue                           | `{"error":"unknown_cmd"}`                                                                                |

Erreurs possibles de `permit_join` : `{"error":"not_on_network"}` (réseau pas encore formé ou rejoint), `{"error":"unsupported_role"}` (End Device), `{"error":"permit_join_failed"}`.

### Exemple côté Heltec (Arduino / ESP32-S3)

```cpp
// Remplace RX_PIN / TX_PIN par deux GPIO libres du Heltec V3.
constexpr int RX_PIN = /* GPIO relié au GPIO24 du H2 */ 0;
constexpr int TX_PIN = /* GPIO relié au GPIO23 du H2 */ 0;

void setup() {
  Serial1.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN);
  Serial1.print("{\"cmd\":\"status\"}\n");       // optionnel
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

## Modèle Zigbee

**Endpoint 1**, profil HA, device ID `0x0302` (Temperature Sensor) :

| Cluster | Rôle    | Usage                                                                  |
|---------|---------|------------------------------------------------------------------------|
| `0x0000` Basic | serveur | fabricant `DIY`, modèle `H2-TEMP-UART`                          |
| `0x0003` Identify | serveur |                                                              |
| `0x0402` Temperature Measurement | **client** | cible des bindings, reçoit les rapports des sondes |
| `0x0402` Temperature Measurement | serveur | recopie la dernière valeur reçue (lisible/reportable)  |

Binding automatique (`CONFIG_APP_AUTO_BIND`, activé par défaut) :
- à chaque *Device Announce* (une sonde qui rejoint ou réannonce), un *Match_Desc* `0x0402` est envoyé à cette sonde ;
- au démarrage, un *Match_Desc* est diffusé à tous les appareils toujours à l'écoute ;
- pour chaque sonde trouvée : `IEEE_addr_req` → `Bind_req` (sonde `0x0402` → H2 endpoint 1) → *Configure Reporting* → lecture de la valeur.

## Configuration (`idf.py menuconfig` → *H2 Zigbee -> UART bridge*)

| Option | Défaut | Rôle |
|--------|--------|------|
| Zigbee role | **Coordinator** | Coordinator / Router (End Device : voir plus bas) |
| Channel | 0 (auto) | canal 11–26 fixe, ou scan automatique |
| Max direct children | 16 | enfants directs (sondes sur pile) du coordinateur |
| Permit-join at boot / duration | oui / 180 s | ouverture automatique au démarrage |
| BOOT button / GPIO | oui / 9 | appui court = permit-join, 10 s = factory reset |
| UART port / TX / RX / baud | 1 / 24 / 23 / 115200 | liaison Heltec |
| Include source in JSON | non | ajoute `src` et `ep` |
| Auto-bind, reporting min/max/Δ | oui, 10 s / 300 s / 0,10 °C | |

## Build et flash

Prérequis : [ESP-IDF v5.5.x](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32h2/get-started/linux-macos-setup.html) (testé avec **v5.5.6**). `espressif/esp-zigbee-lib` et `espressif/esp-zboss-lib` (`~1.6.9`) sont téléchargés automatiquement ; les versions exactes sont figées dans `dependencies.lock`.

```bash
. ~/esp/esp-idf/export.sh
idf.py set-target esp32h2          # une fois (régénère sdkconfig)
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

La SuperMini apparaît comme `/dev/ttyACM0` (Espressif USB JTAG/serial, `303a:1001`). Sous Linux, l'utilisateur doit appartenir au groupe `dialout`. Vérifie le port avant de flasher si d'autres adaptateurs Zigbee sont branchés.

### Changer de rôle

```bash
# Router : rejoint un réseau existant (LiXee-Box, Z2M, ZHA…)
idf.py -B build-router -D SDKCONFIG=build-router/sdkconfig \
       -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.router" build
idf.py -B build-router -D SDKCONFIG=build-router/sdkconfig -p /dev/ttyACM0 flash

# End Device
idf.py -B build-zed -D SDKCONFIG=build-zed/sdkconfig \
       -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.zed" build
idf.py -B build-zed -D SDKCONFIG=build-zed/sdkconfig -p /dev/ttyACM0 flash
```

En changeant de rôle, efface le réseau mémorisé : `{"cmd":"factory_reset"}`, ou `idf.py -p /dev/ttyACM0 erase-flash` avant le flash. En Router ou End Device, l'H2 cherche un réseau ouvert et réessaie toutes les 5 s. Ouvre alors le permit-join sur le coordinateur existant. Le binding peut aussi s'y faire manuellement (Zigbee2MQTT : *sonde → Bind → « H2-TEMP-UART », endpoint 1 → Temperature*).

### Si le flash échoue (port introuvable, « Failed to connect »)

Passe la carte en mode bootloader :
1. maintiens **BOOT** enfoncé ;
2. appuie puis relâche **RESET** ;
3. relâche **BOOT** ;
4. relance `idf.py -p /dev/ttyACM0 flash`, puis appuie sur **RESET** une fois le flash terminé.

## Arborescence

```
├── CMakeLists.txt              projet ESP-IDF
├── partitions.csv              nvs, phy, app 1,75 Mo, zb_storage (réseau), zb_fct
├── sdkconfig.defaults          esp32h2, Zigbee ZC/ZR, rôle Coordinateur, console USB
├── sdkconfig.defaults.router   surcharge : Router (rejoint un réseau existant)
├── sdkconfig.defaults.zed      surcharge : End Device
├── dependencies.lock           versions figées des composants Zigbee
└── main/
    ├── app_main.c              pile Zigbee, formation/permit-join, 0x0402, binding, bouton
    ├── uart_link.c / .h        UART1 : émission JSON, réception des lignes
    ├── Kconfig.projbuild       options (rôle, canal, permit-join, bouton, UART, reporting)
    └── idf_component.yml       dépendances esp-zigbee-lib / esp-zboss-lib
```
