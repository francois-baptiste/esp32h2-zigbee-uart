# esp32h2-zigbee-uart

Firmware ESP-IDF pour **ESP32-H2 SuperMini** : la carte est le **coordinateur Zigbee 3.0 autonome, multi-sondes** de son propre réseau, en remplacement complet d'une LiXee-Box. Les sondes s'appairent directement sur l'H2. Il reçoit leurs mesures et les retransmet en **UART, une ligne JSON par mesure**, vers un **Heltec WiFi LoRa 32 V3** (ESP32-S3) qui exécute OpenFrisquetVisio :

- température (`0x0402`), humidité (`0x0405`), pression (`0x0403`), batterie (`0x0001`) ;
- chaque sonde est identifiée par son **adresse IEEE** (64 bits, immuable), en plus de son adresse réseau courte, qui peut changer ;
- fabricant et modèle (`0x0000` Basic) sont lus à l'appairage. Une table d'au plus 16 appareils est conservée en NVS.

Côté Heltec, la passerelle est intégrée à OpenFrisquetVisio dans le fork
[francois-baptiste/OpenFrisquetVisio](https://github.com/francois-baptiste/OpenFrisquetVisio/tree/feature/portail-satellite-virtuel)
(branche `feature/portail-satellite-virtuel`, section
[Passerelle Zigbee multi-sondes](https://github.com/francois-baptiste/OpenFrisquetVisio/tree/feature/portail-satellite-virtuel#-passerelle-zigbee-multi-sondes-esp32-h2-en-uart1)) :
publication MQTT de chaque sonde, et choix par zone d'une sonde ou d'une fusion
(min, max, moyenne) comme température ambiante. Projet d'origine :
[FreedomNX/OpenFrisquetVisio](https://github.com/FreedomNX/OpenFrisquetVisio).

```
 Sondes Zigbee ──(rapports ZCL)──► ESP32-H2 SuperMini ──UART1 115200──► Heltec V3 (OpenFrisquetVisio)
                                   Coordinateur (PAN propre)
     {"ieee":"00158d0001234567","src":"0xF5CE","ep":1,"temp":21.6,"unit":"C"}\n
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

### Appairer une sonde

1. Ouvre le permit-join : redémarre l'H2, ou fais un appui court sur BOOT, ou envoie `{"cmd":"permit_join"}`. Les logs affichent `Network 0x…. OPEN for joining (180 s)`.
2. Mets la sonde en mode appairage, en suivant sa notice (en général, appui long sur son bouton jusqu'au clignotement). Si elle était appairée à la LiXee-Box, elle doit d'abord la quitter : le reset de la sonde suffit.
3. Au *Device Announce*, l'H2 enregistre l'IEEE de la sonde, émet `{"event":"device_joined",…}` sur l'UART et lance son **interview**, visible dans les logs :
   - lecture immédiate de `manufacturer` et `model` (Basic, endpoint 1), pendant que la sonde est encore réveillée ;
   - `Active_EP_req`, puis `Simple_Desc_req` sur chaque endpoint, pour savoir quels clusters la sonde expose (`0xf5ce endpoints: temp=1 hum=1 press=0 power=1 basic=1`) ;
   - pour **chaque cluster présent seulement** : `Bind_req` (sonde → H2 endpoint 1), *Configure Reporting*, puis lecture de la valeur ;
   - `Interview of … complete`, puis `{"event":"device_ready",…}` sur l'UART.
4. Garde la sonde **près de l'H2 et réveillée** pendant ces quelques secondes (appuie brièvement sur son bouton si besoin).

**Sondes sur pile (Sleepy End Devices).** Les requêtes sont envoyées une par une, chacune avec un délai de garde de 20 s. Une sonde qui se rendort en cours d'interview n'est pas perdue : sa table reste marquée « non prête » (`"ready":false`). L'interview est relancée automatiquement la prochaine fois que la sonde envoie un rapport, donc quand elle est réveillée, au plus une fois toutes les 10 min. Une sonde qui ne gère qu'une partie des clusters (température seule, par exemple) est configurée pour ceux-là seulement.

Les sondes qui envoient d'office leurs rapports au coordinateur (endpoint 1) sont aussi prises en compte, même sans binding. Les sondes appairées avec un ancien firmware sont reprises sans réappairage : leur IEEE est retrouvée dans la table de voisins ou d'adresses de la pile, et leur interview se fait au premier rapport reçu.

> Compatibilité : les sondes qui respectent le standard ZCL (*Configure Reporting*, par ex. Sonoff SNZB-02, la plupart des Tuya, Philips/Hue…) fonctionnent directement. Certaines sondes Xiaomi/Aqara ont des comportements propriétaires (rapports spécifiques, tendance à quitter un réseau qu'elles « n'aiment pas ») : à tester au cas par cas.

## Protocole série

UART 115200 bauds, 8N1, sans contrôle de flux. Texte ASCII, **un objet JSON par ligne**, terminé par `\n`. Les `\r` sont ignorés.

### H2 → Heltec : mesures

Chaque ligne de mesure commence par l'identité de la sonde, puis porte **une** grandeur :

```json
{"ieee":"00158d0001234567","src":"0xF5CE","ep":1,"temp":21.6,"unit":"C"}
{"ieee":"00158d0001234567","src":"0xF5CE","ep":1,"hum":48.2}
{"ieee":"00158d0001234567","src":"0xF5CE","ep":1,"press":1013}
{"ieee":"00158d0001234567","src":"0xF5CE","ep":1,"batt":92,"volt":3000}
```

| Champ | Type | Signification |
|-------|------|---------------|
| `ieee` | chaîne, 16 hex minuscules | **identifiant permanent** de la sonde (MSB en premier, comme Zigbee2MQTT sans `0x`). Vaut `null` dans le cas rare où l'IEEE n'est pas encore résolue (une requête `IEEE_addr_req` est alors en cours) |
| `src` | chaîne `"0xNNNN"` | adresse réseau courte actuelle (**peut changer** après un réappairage) |
| `ep` | entier | endpoint de la sonde qui a émis la valeur |
| `temp` + `unit` | nombre (°C, ≤ 2 décimales) + `"C"` | `0x0402` MeasuredValue / 100, par ex. `21.34`, `-0.5`, `20.0`. Format inchangé : un parseur qui ne lit que `temp` continue de fonctionner |
| `hum` | nombre (%, ≤ 2 décimales) | `0x0405` MeasuredValue / 100, par ex. `48.2` |
| `press` | entier (hPa) | `0x0403` MeasuredValue (0,1 kPa = 1 hPa) |
| `batt` | entier 0–100 (%) | `0x0001` attribut `0x0021` / 2 |
| `volt` | entier (mV) | `0x0001` attribut `0x0020` × 100 |

- Une ligne est émise à chaque rapport d'attribut ou réponse de lecture reçue, quelle que soit la sonde.
- `batt` et `volt` sont regroupés sur une même ligne quand ils arrivent ensemble ; l'un ou l'autre peut manquer selon la sonde.
- Les valeurs invalides (`0x8000`, `0xFFFF`, `0xFF`) ne sont pas transmises.
- Reporting demandé aux sondes :
  - mesures : min 10 s, max 300 s, Δ 0,10 °C / 1 % HR / 1 hPa ;
  - batterie : min 1 h, max 12 h.

### H2 → Heltec : événements

| Ligne | Quand |
|-------|-------|
| `{"event":"device_joined","ieee":"…","src":"0x…"}` | une sonde rejoint ou réannonce le réseau |
| `{"event":"device_ready","ieee":"…","src":"0x…","model":"…"}` | l'interview (binding + reporting) est terminée |
| `{"event":"device_left","ieee":"…","src":"0x…"}` | une sonde a quitté le réseau, et elle est retirée de la table |

Hormis les mesures, les événements et les réponses aux commandes, l'H2 n'émet aucune ligne spontanée. Côté Heltec, identifie chaque ligne **par sa clé** (`temp`/`hum`/`press`/`batt`, `event`, `device`, `status`, `error`), et ignore les clés inconnues.

Toutes les lignes émises font **au plus 254 caractères** (+ `\n`) : un tampon de réception de 255 octets suffit côté Heltec.

### Heltec → H2 : commandes

Les lignes qui ne commencent pas par `{` sont ignorées sans réponse (bannière de boot, bruit), tout comme les lignes JSON **sans clé `"cmd"`**. Un écho de nos propres lignes, par le Heltec ou par une boucle TX/RX, ne déclenche donc jamais de réponse. Les espaces autour de `:` sont tolérés. Lignes de 255 caractères maximum.

Pour tester sans le Heltec, les mêmes commandes peuvent être tapées dans la console USB (`idf.py -p /dev/ttyACM0 monitor`). Les réponses partent sur l'UART1 et apparaissent dans les logs (`TX …`). Option *Also accept the JSON commands on the USB console*, activée par défaut.

| Commande                                    | Réponse                                                                                                  |
|---------------------------------------------|----------------------------------------------------------------------------------------------------------|
| `{"cmd":"status"}`                          | `{"status":"joined","role":"coordinator","pan":"0xA818","ch":15,"addr":"0x0000","permit_join":142,"devices":1}`. `permit_join` = secondes restantes (0 = fermé), `devices` = appareils connus. Avant la formation : `{"status":"forming","role":"coordinator"}` (en Router : `"searching"`) |
| `{"cmd":"devices"}`                         | **une ligne par appareil connu**, puis `{"status":"devices_end","count":N}` (voir ci-dessous)            |
| `{"cmd":"permit_join"}`                     | `{"status":"permit_join","duration":180}`                                                                |
| `{"cmd":"permit_join","duration":N}`        | `{"status":"permit_join","duration":N}`, N borné à 0–254, `0` ferme le réseau                          |
| `{"cmd":"factory_reset"}`                   | `{"status":"factory_reset"}`, puis effacement du réseau **et de la table d'appareils**, redémarrage et formation d'un nouveau réseau |
| commande inconnue                           | `{"error":"unknown_cmd"}`                                                                                |

Erreurs possibles de `permit_join` : `{"error":"not_on_network"}` (réseau pas encore formé ou rejoint), `{"error":"unsupported_role"}` (End Device), `{"error":"permit_join_failed"}`.

Exemple de réponse à `{"cmd":"devices"}` :

```json
{"device":{"ieee":"00158d0001234567","src":"0xF5CE","ep":1,"manuf":"eWeLink","model":"TH01","clusters":["temp","hum","batt"],"ready":true,"last_seen":42,"temp":21.6}}
{"status":"devices_end","count":1}
```

| Champ | Signification |
|-------|---------------|
| `ieee`, `src` | identifiant permanent et adresse courte actuelle |
| `ep` | premier endpoint « utile » de la sonde, `0` si encore inconnu |
| `manuf`, `model` | Basic `0x0004` / `0x0005`, chaîne vide si pas encore lus (32 caractères max) |
| `clusters` | clusters de mesure exposés par la sonde, parmi `temp`, `hum`, `press`, `batt` |
| `ready` | `true` quand l'interview est terminée (binding + reporting configurés) |
| `last_seen` | secondes depuis la dernière trame reçue, `null` si rien depuis le démarrage de l'H2 |
| `temp` | dernière température reçue depuis le démarrage, absente sinon |

### Exemple côté Heltec (Arduino / ESP32-S3, ArduinoJson v7)

Lecture **non bloquante** (pas de `readStringUntil()`, qui bloquerait `loop()`), une sonde identifiée par son IEEE :

```cpp
#include <ArduinoJson.h>

constexpr int RX_PIN = 47;                    // <- GPIO24 de l'H2 (à adapter)
constexpr int TX_PIN = 48;                    // -> GPIO23 de l'H2 (à adapter)
const char *ROOM_SENSOR = "00158d0001234567"; // IEEE de la sonde d'ambiance

static char buf[256];
static size_t len = 0;

void handleLine(const char *line) {
  if (line[0] != '{') return;                 // boot ROM de l'H2, bruit
  JsonDocument doc;
  if (deserializeJson(doc, line)) return;     // ligne tronquée -> ignorée
  const char *ieee = doc["ieee"] | "";
  if (doc["temp"].is<float>() && strcmp(ieee, ROOM_SENSOR) == 0) {
    float t = doc["temp"];                    // -> température ambiante
  } else if (doc["hum"].is<float>()) {
    // humidité de la sonde `ieee`
  } else if (doc["batt"].is<int>()) {
    // pile faible si doc["batt"] < 15
  } else if (doc["device"].is<JsonObject>()) {
    // réponse à {"cmd":"devices"} : doc["device"]["model"], ...
  }
}

void setup() {
  Serial1.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN);
  Serial1.print("{\"cmd\":\"devices\"}\n");   // liste des sondes connues
}

void loop() {
  while (Serial1.available()) {
    char c = Serial1.read();
    if (c == '\r') continue;
    if (c == '\n') { buf[len] = 0; if (len) handleLine(buf); len = 0; continue; }
    if (len < sizeof(buf) - 1) buf[len++] = c;
  }
}
```

## Modèle Zigbee

**Endpoint 1**, profil HA, device ID `0x0302` (Temperature Sensor) :

| Cluster | Rôle    | Usage                                                                  |
|---------|---------|------------------------------------------------------------------------|
| `0x0000` Basic | serveur | fabricant `DIY`, modèle `H2-TEMP-UART`                          |
| `0x0000` Basic | client | reçoit `manufacturer` / `model` des sondes                       |
| `0x0001` Power Configuration | client | batterie des sondes                                  |
| `0x0003` Identify | serveur |                                                              |
| `0x0402` Temperature Measurement | **client** | cible des bindings, reçoit les rapports des sondes |
| `0x0402` Temperature Measurement | serveur | recopie la dernière température reçue (lisible/reportable) |
| `0x0403` Pressure Measurement | client | cible des bindings                                    |
| `0x0405` Relative Humidity Measurement | client | cible des bindings                           |

Interview automatique (`CONFIG_APP_AUTO_BIND`, activé par défaut) :
- à chaque *Device Announce* : `Active_EP_req` → `Simple_Desc_req` (chaque endpoint) → lecture Basic → pour chaque cluster présent, `Bind_req` (sonde → H2 endpoint 1) → *Configure Reporting* → lecture de la valeur ;
- les interviews passent une par une (file d'attente), et une étape sans réponse est abandonnée au bout de 20 s ;
- une sonde entendue mais pas encore « prête » est réinterviewée quand elle envoie un rapport, au plus une fois toutes les 10 min ;
- au démarrage, un *Match_Desc* (`0x0402`/`0x0405`/`0x0403`) est diffusé à tous les appareils toujours à l'écoute, et la table des voisins est importée.

Table des appareils : jusqu'à 16 entrées (`CONFIG_APP_MAX_DEVICES`, 32 au plus), stockées en NVS (espace `h2zb`). Elle contient l'IEEE, l'adresse courte actuelle, les endpoints par cluster, le fabricant et le modèle. Quand la table est pleine, l'appareil entendu le moins récemment est oublié. Les dernières valeurs mesurées restent en RAM seulement.

## Configuration (`idf.py menuconfig` → *H2 Zigbee -> UART bridge*)

| Option | Défaut | Rôle |
|--------|--------|------|
| Zigbee role | **Coordinator** | Coordinator / Router (End Device : voir plus bas) |
| Channel | 0 (auto) | canal 11–26 fixe, ou scan automatique |
| Max direct children | 16 | enfants directs (sondes sur pile) du coordinateur |
| Permit-join at boot / duration | oui / 180 s | ouverture automatique au démarrage |
| BOOT button / GPIO | oui / 9 | appui court = permit-join, 10 s = factory reset |
| UART port / TX / RX / baud | 1 / 24 / 23 / 115200 | liaison Heltec |
| Commands on USB console | oui | mêmes commandes depuis `idf.py monitor` (banc de test) |
| Max devices remembered | 16 | taille de la table IEEE en NVS (≤ 32) |
| Interview / auto-bind | oui | découverte, binding et reporting des sondes |
| Reporting min / max | 10 s / 300 s | température, humidité, pression |
| Δ température / humidité / pression | 0,10 °C / 1 % HR / 1 hPa | |
| Reporting batterie min / max | 3600 s / 43200 s | |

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
    ├── app_main.c              pile Zigbee, formation/permit-join, interview, binding, commandes, bouton
    ├── dev_table.c / .h        table des appareils (IEEE ↔ adresse courte, clusters, modèle) en NVS, formatage JSON
    ├── uart_link.c / .h        UART1 : émission et réception des lignes
    ├── Kconfig.projbuild       options (rôle, canal, permit-join, bouton, UART, table, reporting)
    └── idf_component.yml       dépendances esp-zigbee-lib / esp-zboss-lib
```

## Licence

[GPL-3.0](LICENSE), comme OpenFrisquetVisio.
