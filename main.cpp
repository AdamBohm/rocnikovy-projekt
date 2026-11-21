#include <Arduino.h>
#include <TinyGPS++.h>
#include <HardwareSerial.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// --- Akcelerometr ---
Adafruit_MPU6050 mpu;
bool mpuPripojeno = false;

// --- WI-FI A WEBSERVER ---
const char *AP_SSID = "RaceBox_AP";
const char *AP_PASS = "12345678";
WebServer server(80);

// --- GPS ---
TinyGPSPlus gps;
HardwareSerial GPS_Serial(2);
const int RX_PIN = 18;
const int TX_PIN = 17;

// --- OLED DISPLEJ ---
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// --- TELEMETRIE ---
enum StavMereni
{
  CEKA_NA_START,
  PROBIHA_MERENI,
  DOKONCENO
};
StavMereni stav = CEKA_NA_START;
unsigned long cas_startu = 0;
float vysledny_cas = 0.0;
float aktualni_rychlost = 0.0;
int pocet_satelitu = 0;
unsigned long posledni_aktualizace = 0;

void zmer_zrychleni(float v)
{
  aktualni_rychlost = v;
  switch (stav)
  {
  case CEKA_NA_START:
    if (aktualni_rychlost > 1.0)
    {
      cas_startu = millis();
      stav = PROBIHA_MERENI;
      Serial.println(">>> START MERENI <<<");
    }
    break;
  case PROBIHA_MERENI:
    if (aktualni_rychlost >= 100.0)
    {
      vysledny_cas = (millis() - cas_startu) / 1000.0;
      stav = DOKONCENO;
      Serial.printf(">>> CIL: 0-100 km/h za %.2f s <<<\n", vysledny_cas);
    }
    else if (aktualni_rychlost < 0.5 && (millis() - cas_startu > 2000))
    {
      stav = CEKA_NA_START;
    }
    break;
  case DOKONCENO:
    if (aktualni_rychlost < 1.0)
    {
      stav = CEKA_NA_START;
      vysledny_cas = 0.0; // Resetuje interval pro znovu začátek
    }
    break;
  }
}

void handleRoot()
{
  // HTML zustava stejne, jen je tu pro zkraceni zjednoduseno (pouzije se puvodni layout)
  String html = R"rawliteral(
  <!DOCTYPE html><html lang="cs"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
  <title>RaceBox</title><style>
  body{font-family:sans-serif;background:#0f1115;color:#fff;text-align:center;padding:20px;}
  .card{background:#1a1d24;border-radius:16px;padding:25px;max-width:340px;margin:auto;}
  .speed{font-size:72px;color:#00e676;font-weight:bold;}
  .time-val{font-size:32px;color:#29b6f6;font-weight:bold;}
  </style></head><body>
  <div class="card">
    <div>RYCHLOST</div><div id="spd" class="speed">0.0</div><div>km/h</div>
    <br><div id="stat">Cekam na rozjezd</div><br>
    <div>0-100 km/h</div><div id="timer" class="time-val">-- s</div><br>
    <div id="sat">Satelity: 0</div>
  </div>
  <script>
    setInterval(() => {
      fetch('/api/telemetry').then(r => r.json()).then(d => {
        document.getElementById('spd').innerText = d.speed.toFixed(1);
        document.getElementById('stat').innerText = d.status;
        document.getElementById('timer').innerText = d.time.toFixed(2) + " s";
        document.getElementById('sat').innerText = "Satelity: " + d.satellites;
      });
    }, 200);
  </script></body></html>)rawliteral";
  server.send(200, "text/html", html);
}

void handleTelemetryApi()
{
  String statusText = (stav == PROBIHA_MERENI) ? "Merim..." : (stav == DOKONCENO ? "Hotovo!" : "Cekam");
  float beziciCas = (stav == PROBIHA_MERENI) ? (millis() - cas_startu) / 1000.0 : vysledny_cas;

  String json = "{\"speed\":" + String(aktualni_rychlost, 1) + ",\"status\":\"" + statusText + "\",\"time\":" + String(beziciCas, 2) + ",\"satellites\":" + String(pocet_satelitu) + "}";
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", json);
}

void aktualizujVystupy()
{
  // 1. Vypis do Serial Monitoru
  Serial.printf("Satelity: %d | Rychlost: %.1f km/h | Cas: %.2f s\n",
                pocet_satelitu, aktualni_rychlost,
                (stav == PROBIHA_MERENI) ? (millis() - cas_startu) / 1000.0 : vysledny_cas);
  // Převod dat z akcelerometru na přetížení v G
  if (mpuPripojeno)
  {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    Serial.printf("G-force -> X: %.2f G | Y: %.2f G | Z: %.2f G\n",
                  a.acceleration.x / 9.81,
                  a.acceleration.y / 9.81,
                  a.acceleration.z / 9.81);
  }
  else
  {
    Serial.println("G-force -> CHYBA: MPU-6050 nepripojeno!");
  }

  // 2. Vypis na OLED displej
  display.clearDisplay();
  display.setTextColor(WHITE);

  // Rychlost
  display.setTextSize(3);
  display.setCursor(0, 0);
  display.print((int)aktualni_rychlost);
  display.setTextSize(1);
  display.print(" km/h");

  // Cas
  display.setCursor(0, 35);
  display.setTextSize(2);
  if (stav == CEKA_NA_START)
    display.print("0.00 s");
  else if (stav == PROBIHA_MERENI)
    display.print((millis() - cas_startu) / 1000.0, 2);
  else
    display.print(vysledny_cas, 2);

  // Satelity a stav na spodnim radku
  display.setTextSize(1);
  display.setCursor(0, 56);
  display.printf("Sat: %d | ", pocet_satelitu);
  if (stav == CEKA_NA_START)
    display.print("Cekam");
  else if (stav == PROBIHA_MERENI)
    display.print("Merim");
  else
    display.print("Cil");

  display.display();
}

void setup()
{
  Serial.begin(115200);

  // I2C pro displej na pinech 8 a 9
  Wire.begin(8, 9);
  // Inicializace Akcelerometru
  if (!mpu.begin(0x68, &Wire))
  {
    Serial.println("Chyba: MPU-6050 nenalezen!");
  }
  else
  {
    Serial.println("MPU-6050 uspesne pripojen!");
    mpuPripojeno = true;
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }
  // Inicializace displaye
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C))
  {
    Serial.println("Chyba: OLED nenalezen!");
  }
  display.clearDisplay();
  display.display();

  // GPS pevne na 9600 baud
  GPS_Serial.begin(9600, SERIAL_8N1, RX_PIN, TX_PIN);

  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/telemetry", HTTP_GET, handleTelemetryApi);
  server.begin();
}

void loop()
{
  server.handleClient();

  // Cteni GPS dat
  while (GPS_Serial.available() > 0)
  {
    char c = GPS_Serial.read();
    //Serial.print(c); // Vypíše přesně to, co leze z modulu
    if (gps.encode(c))
    {
      if (gps.satellites.isUpdated())
        pocet_satelitu = gps.satellites.value();
      if (gps.speed.isUpdated())
        zmer_zrychleni(gps.speed.kmph());
    }
  }

  // Aktualizace OLED a konzole kazdych 250 ms (aby se nebrzdila GPS)
  if (millis() - posledni_aktualizace > 250)
  {
    posledni_aktualizace = millis();
    aktualizujVystupy();
  }
  
  // Simulace rychlosti odesláním čísla ze Serial Monitoru
  /*if (Serial.available() > 0)
  {
    float simulovana_rychlost = Serial.parseFloat();
    if (simulovana_rychlost >= 0)
    {
      Serial.printf("SIMULACE: %.1f km/h\n", simulovana_rychlost);
      zmer_zrychleni(simulovana_rychlost);
    }
  }*/
}