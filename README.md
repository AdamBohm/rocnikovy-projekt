# RaceBox – Automobilová telemetrie na ESP32-S3

Přenosný telemetrický systém postavený na mikrokontroléru **ESP32-S3**, který měří zrychlení vozidla, monitoruje přetížení (G-force), zaznamenává projetou trasu na MicroSD kartu a zobrazuje ji na interaktivní mapě (Mapy.com / Leaflet.js) s barevným rozlišením podle intenzity manévrů.

<!-- TODO: Doplň vlastní fotky a screenshoty do složky docs/ nebo img/ -->
<!-- ![Hardware v 3D krabičce](img/hardware.jpg) -->
<!-- ![Mapa trasy na Mapy.com](img/mapa.jpg) -->

## Hlavní funkce

- **Paralelní měření zrychlení a sprintů:** Automaticky měří `0–100 km/h`, `60–100 km/h`, `80–120 km/h`, `100–200 km/h`, `0–200 km/h`, `1/8 míle` a `1/4 míle` (včetně cílové rychlosti *trap speed*).
- **Lineární interpolace 1Hz GPS:** Přepočítává přesný okamžik překročení cílové rychlosti či vzdálenosti mezi dvěma vzorky modulu NEO-6M.
- **25Hz G-meter s filtrací otřesů:** Měří podélné a příčné přetížení pomocí MPU-6050 s hardwarovým 10Hz filtrem a exponenciálním vyhlazením proti falešným špičkám z nerovností vozovky.
- **Autonomní ovládání bez mobilu:** 0,96" OLED displej (SSD1306) se 3 obrazovkami (Jízda, Info s IP adresou, rolovací „filmové titulky“ s kompletními výsledky) a 3 fyzická tlačítka s podporou krátkého i dlouhého stisku.
- **Záznam na MicroSD kartu (CSV):**
  - Trasy (`/jizda_001.csv`, `/jizda_002.csv`, …) s 1Hz GPS polohou, rychlostí a sekundovým maximem přetížení.
  - Výsledky sprintů (`/vysledky.csv`) formátované pro český Excel (oddělovač `;`, desetinná čárka `,`).
- **Webové rozhraní a interaktivní mapa (`/map`):** Duální Wi-Fi režim (`WIFI_AP_STA`) poskytuje vlastní síť `RaceBox_AP` (`192.168.4.1`) i připojení k domácí Wi-Fi/hotspotu. Trasa se vykresluje barevně podle přetížení (`< 0,35 G` zeleně, `0,35–0,65 G` oranžově, `> 0,65 G` červeně) s automatickým přepnutím na offline plátno `<canvas>` bez internetu.

---

## Hardware a zapojení (Pinout)

| Komponenta | Sběrnice / Typ | Piny na ESP32-S3 | Napájení |
| :--- | :--- | :--- | :--- |
| **ESP32-S3 N16R8** | Řídicí jednotka | – | USB-C (5 V) |
| **OLED 0,96" (SSD1306)** | I2C (`0x3C`, 400 kHz) | SDA = `GPIO 8`, SCL = `GPIO 9` | `3V3` |
| **GY-521 (MPU-6050)** | I2C (`0x68`, 400 kHz) | SDA = `GPIO 8`, SCL = `GPIO 9` | `3V3` |
| **GPS NEO-6M** | UART2 (9600 baud) | RX = `GPIO 18`, TX = `GPIO 17` | `5V` |
| **MicroSD modul (aktivní)** | SPI (4 MHz) | CS = `10`, MOSI = `11`, SCK = `12`, MISO = `13` | `5V` |
| **Modul 3 tlačítek** | Digitální vstup (pull-down) | Enter = `4`, Režim = `5`, REC = `6` | `3V3` |

> **Poznámka k napájení 5 V:** Na vývojové desce ESP32-S3 N16R8 je nutné propájet pájecí propojku **`IN-OUT`**, aby byl na pinu `5V` dostupný výstup 5 V z USB-C portu pro aktivní MicroSD čtečku a GPS modul.

### Ovládání fyzickými tlačítky

| Tlačítko | Pin | Krátký stisk | Dlouhý stisk (1,2 s) |
| :--- | :--- | :--- | :--- |
| **Levé (Enter)** | `GPIO 4` | Zavření titulků / reset měření / zobrazení posledních výsledků | Kalibrace (vynulování) G-senzoru |
| **Prostřední (Režim)** | `GPIO 5` | Přepnutí disciplíny (`0-100`, `0-200`, `1/8 mi`, `1/4 mi`, `Pruzne`) | Přepnutí na Info obrazovku (IP, satelity, G) |
| **Pravé (REC)** | `GPIO 6` | Start / Stop záznamu trasy na MicroSD kartu | – |

---

## REST API

| Metoda | Endpoint | Popis |
| :--- | :--- | :--- |
| `GET` | `/` | Hlavní telemetrický dashboard s živým G-meterem |
| `GET` | `/map` | Interaktivní mapa jízd (Mapy.com / Leaflet.js + offline plátno) |
| `GET` | `/api/telemetry` | Aktuální telemetrie, stav SD a poslední výsledky (JSON) |
| `POST` | `/api/calibrate` | Kalibrace akcelerometru MPU-6050 |
| `POST` | `/api/reset-peak` | Vynulování maximálního zaznamenaného přetížení |
| `POST` | `/api/record/toggle` | Spuštění nebo zastavení záznamu trasy do CSV |
| `GET` | `/api/runs` | Seznam uložených CSV tras na SD kartě + API klíč |
| `GET` | `/api/run?file=...` | Načtení nebo stažení (`&download=1`) konkrétní trasy |
| `GET` | `/api/results` | Stažení souboru `/vysledky.csv` pro Excel |
| `POST` | `/api/demo` | Vygenerování ukázkové trasy `/demo_trasa.csv` na SD kartu |
| `POST` | `/api/delete?file=...` | Smazání vybrané trasy z SD karty |

---

## Sestavení a spuštění (PlatformIO)

1. Naklonuj repozitář a otevři složku projektu ve **VS Code** s rozšířením **PlatformIO**
2. Zkopíruj šablonu `include/secrets.example.h` jako `include/secrets.h`
3. V souboru `include/secrets.h` vyplň své přihlašovací údaje k Wi-Fi/hotspotu a bezplatný API klíč z [developer.mapy.com](https://developer.mapy.com).
4. Naformátuj MicroSD kartu na souborový systém **FAT32** a vlož ji do čtečky.
5. Přelož a nahraj firmware do ESP32-S3 (`PlatformIO: Upload`).
6. Připoj se k Wi-Fi `RaceBox_AP` (`http://192.168.4.1`) nebo na lokální IP adresu zobrazenou na Info obrazovce OLED displeje.
