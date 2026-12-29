# RaceBox – Automobilová telemetrie na ESP32-S3

Přenosný automobilový telemetrický systém postavený na dvoujádrovém mikrokontroléru **ESP32-S3 N16R8** (16 MB Flash, 8 MB PSRAM). Zařízení měří zrychlení a mezičasy vozidla, monitoruje přetížení (G-force), zaznamenává projeté trasy včetně nadmořské výšky na MicroSD kartu a vizualizuje je na interaktivní mapě (Mapy.com / Leaflet.js) s výškovým profilem a analýzou projetých obcí.

<!-- TODO: Doplň vlastní fotky a screenshoty do složky img/ -->
<!-- ![Hardware v 3D krabičce](img/hardware.jpg) -->
<!-- ![Mapa trasy na Mapy.com](img/mapa.jpg) -->

## Hlavní funkce

- **Paralelní měření zrychlení a sprintů:** Automaticky měří `0–100 km/h`, `60–100 km/h`, `80–120 km/h`, `100–200 km/h`, `0–200 km/h`, `1/8 míle` a `1/4 míle` (včetně cílové rychlosti *trap speed*) s lineární interpolací časů.
- **UBX konfigurace GPS NEO-6M (5 Hz + Automotive):** Při startu automaticky přepíná přijímač na `38400 baud`, omezuje NMEA věty jen na `RMC` a `GGA`, nastavuje obnovovací frekvenci **5 Hz** a dynamický model **Automotive** (s automatickým návratem na `9600 baud` u klonů bez podpory UBX) a využívá zvětšený `2 KB` UART RX buffer.
- **50Hz senzorová fúze (GPS + MPU-6050):** Komplementární filtr kombinuje GPS rychlost s podélným zrychlením akcelerometru, průběžně kompenzuje sklon vozovky a pomocí detekce zastavení (ZUPT) eliminuje opožděný doběh rychlosti při dobrzdění na `0 km/h`.
- **G-meter s dvoustupňovou filtrací otřesů:** Měří podélné, příčné i svislé přetížení (s přemapováním os pro svislou montáž v 3D krabičce) s hardwarovým 10Hz filtrem v MPU-6050 a softwarovým exponenciálním vyhlazením.
- **Dual-Core FreeRTOS & PSRAM cache:**
  - **Core 1:** Vyhrazený real-time task pro čtení GPS/IMU, 50Hz fúzi, vyhodnocení sprintů, obsluhu tlačítek, OLED displej a neblokující kruhový RAM buffer pro zápis na SD kartu.
  - **Core 0:** Wi-Fi (`WIFI_AP_STA`), asynchronní webserver (`ESPAsyncWebServer`), 10Hz streamování telemetrie přes **Server-Sent Events (`/events`)** a **PSRAM cache** pro rychlé načítání CSV tras.
- **Autonomní ovládání bez mobilu:** 0,96" OLED displej (SSD1306) se 3 obrazovkami (Jízda, Info s IP/Hz/PSRAM/SPI/výškou, rolovací „filmové titulky“ s výsledky) a 3 fyzická tlačítka (krátký i dlouhý stisk).
- **Záznam na MicroSD kartu (SPI až 16 MHz):**
  - Trasy (`/jizda_001.csv`, …) obsahující čas, souřadnice, rychlost, sekundové špičky G a nadmořskou výšku (`alt`).
  - Výsledky sprintů (`/vysledky.csv`) formátované pro český Microsoft Excel (oddělovač `;`, desetinná čárka `,`).
- **Optimalizovaná interaktivní mapa (`/map`):**
  - Vykreslování v Leaflet.js přes `<canvas>` (`preferCanvas: true`) se slučováním souvislých úseků stejné barvy, jedním rychlým `click` handlerem, klientskou RAM cache a `AbortController` při přepínání jízd.
  - Barevné rozlišení intenzity manévrů (`< 0,35 G` zelená, `0,35–0,65 G` oranžová, `> 0,65 G` červená) a automatický offline režim na HTML5 `<canvas>`.
  - **Výškový profil trasy:** 5bodový klouzavý průměr s hysterezí `3,5 m`, výpočet nastoupaných/naklesaných metrů a graf výšky pod mapou.
  - **Hranice obcí a procenta trasy:** Načítání administrativních hranic (`admin_level=8`) z OpenStreetMap Overpass API a výpočet podílu ujeté vzdálenosti v jednotlivých obcích algoritmem *Ray Casting* (Point-in-Polygon).

---

## Hardware a zapojení (Pinout)

| Komponenta | Sběrnice / Typ | Piny na ESP32-S3 | Napájení |
| :--- | :--- | :--- | :--- |
| **ESP32-S3 N16R8** | Řídicí jednotka (16 MB Flash, 8 MB PSRAM) | – | USB-C (5 V) |
| **OLED 0,96" (SSD1306)** | I2C (`0x3C`, 400 kHz) | SDA = `GPIO 8`, SCL = `GPIO 9` | `3V3` |
| **GY-521 (MPU-6050)** | I2C (`0x68`, 400 kHz) | SDA = `GPIO 8`, SCL = `GPIO 9` | `3V3` |
| **GPS NEO-6M** | UART2 (`38400` / `9600` baud, 2 KB RX) | RX = `GPIO 18`, TX = `GPIO 17` | `5V` |
| **MicroSD modul (aktivní)** | SPI (`16` / `8` / `4 MHz` auto-fallback) | CS = `10`, MOSI = `11`, SCK = `12`, MISO = `13` | `5V` |
| **Modul 3 tlačítek** | Digitální vstup (externí pull-down) | Enter = `4`, Režim = `5`, REC = `6` | `3V3` |

> **Poznámka k napájení:** Na vývojové desce ESP32-S3 N16R8 je nutné propájet pájecí propojku **`IN-OUT`**, aby byl na pinu `5V` dostupný výstup 5 V pro aktivní MicroSD čtečku a GPS modul. Modul tlačítek musí být napájen výhradně z **`3V3`** (GPIO piny ESP32-S3 nejsou 5V tolerantní).

### Ovládání fyzickými tlačítky

| Tlačítko | Pin | Krátký stisk | Dlouhý stisk (1,2 s) |
| :--- | :--- | :--- | :--- |
| **Levé (Enter)** | `GPIO 4` | Zavření titulků / reset měření / zobrazení posledních výsledků | Kalibrace (vynulování) G-senzoru |
| **Prostřední (Režim)** | `GPIO 5` | Přepnutí disciplíny (`0-100`, `0-200`, `1/8 mi`, `1/4 mi`, `Pruzne`) | Přepnutí na Info obrazovku (IP, satelity, Hz, výška, PSRAM, SPI) |
| **Pravé (REC)** | `GPIO 6` | Start / Stop záznamu trasy na MicroSD kartu | – |

---

## REST API a SSE

| Metoda | Endpoint | Popis |
| :--- | :--- | :--- |
| `GET` | `/` | Hlavní telemetrický dashboard s živým G-meterem (SSE) |
| `GET` | `/map` | Interaktivní mapa jízd (Mapy.com / Leaflet Canvas + výškový profil + hranice obcí) |
| `SSE` | `/events` | 10Hz real-time stream telemetrie (`event: telemetry`) |
| `GET` | `/api/telemetry` | Jednorázový snímek aktuální telemetrie a výsledků (JSON) |
| `POST` | `/api/calibrate` | Kalibrace akcelerometru MPU-6050 |
| `POST` | `/api/reset-peak` | Vynulování maximálního zaznamenaného přetížení |
| `POST` | `/api/record/toggle` | Spuštění nebo zastavení záznamu trasy do CSV |
| `GET` | `/api/runs` | Seznam uložených CSV tras na SD kartě + API klíč |
| `GET` | `/api/run?file=...` | Načtení (přes PSRAM cache) nebo stažení (`&download=1`) vybrané trasy |
| `GET` | `/api/results` | Stažení souboru `/vysledky.csv` pro Excel |
| `POST` | `/api/demo` | Vygenerování ukázkové trasy `/demo_trasa.csv` včetně výškového profilu |
| `POST` | `/api/delete?file=...` | Smazání vybrané trasy z SD karty a zneplatnění cache |

---

## Sestavení a spuštění (PlatformIO)

1. Naklonuj repozitář a otevři složku projektu ve **VS Code** s rozšířením **PlatformIO**.
2. Zkopíruj šablonu `include/secrets.example.h` jako `include/secrets.h` (soubor je vyloučen v `.gitignore`).
3. V `include/secrets.h` vyplň přihlašovací údaje k Wi-Fi/hotspotu a bezplatný API klíč z [developer.mapy.com](https://developer.mapy.com).
4. Naformátuj MicroSD kartu na souborový systém **FAT32** a vlož ji do čtečky.
5. Přelož a nahraj firmware do ESP32-S3 (`PlatformIO: Upload`) – závislosti včetně `ESP32Async/AsyncTCP` a `ESP32Async/ESPAsyncWebServer` se stáhnou automaticky dle `platformio.ini`.
6. Připoj se k Wi-Fi `RaceBox_AP` (`http://192.168.4.1`) nebo na lokální IP adresu zobrazenou na Info obrazovce OLED displeje.