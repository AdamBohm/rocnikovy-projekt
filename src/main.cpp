#include <Arduino.h>
#include <TinyGPS++.h>
#include <HardwareSerial.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>
#include <memory>
#include "secrets.h"

// ==========================================
// 1. KONFIGURACE WI-FI, MAPY.COM A IMU OS
// ==========================================
const char *AP_SSID      = SECRET_AP_SSID;
const char *AP_PASS      = SECRET_AP_PASS;
const char *STA_SSID     = SECRET_STA_SSID;
const char *STA_PASS     = SECRET_STA_PASS;
const char *MAPY_API_KEY = SECRET_MAPY_API_KEY;

// Mapování vodorovných os MPU-6050 podle usazení v krabičce
// Směr os pro svislé uchycení GY-521 na boční stěně krabičky
// Pokud některá osa reaguje opačně, změň u ní -1.0f na 1.0f (nebo naopak)
#define IMU_ZNAK_BOK     -1.0f   // Příčná osa (Z senzoru -> doleva/doprava)
#define IMU_ZNAK_DOPREDU 1.0f   // Podélná osa (X senzoru -> nahoru/dolů + fúze rychlosti)
#define IMU_ZNAK_NAHORU   1.0f   // Svislá osa (Y senzoru -> pouze hodnota Z)
#define POUZIT_FUZI_IMU   true   // 50Hz fúze GPS + MPU-6050

AsyncWebServer server(80);
AsyncEventSource events("/events");

// ==========================================
// 2. HARDWAROVÉ PINY A MUTEXY (FREERTOS)
// ==========================================
TinyGPSPlus gps;
HardwareSerial GPS_Serial(2);
const int RX_PIN = 18;
const int TX_PIN = 17;

#define SD_CS   10
#define SD_MOSI 11
#define SD_SCK  12
#define SD_MISO 13

// 3 fyzická tlačítka (externí pull-down rezistory, napájení 3V3, GPIO jako INPUT)
#define BTN_ENTER_PIN 4  // Levé: Enter / Reset / dlouhý = kalibrace G
#define BTN_MODE_PIN  5  // Prostřední: Režim / dlouhý = Info displej
#define BTN_REC_PIN   6  // Pravé: Start / Stop záznamu na SD
#define BTN_STISK HIGH
#define BTN_KLID  LOW

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

SemaphoreHandle_t stateMutex = nullptr;
SemaphoreHandle_t sdMutex    = nullptr;
SemaphoreHandle_t cacheMutex = nullptr;

// Příznaky příkazů z webu (Core 0 -> provede Core 1 bez kolize na I2C/SPI)
volatile bool cmdCalibrate = false;
volatile bool cmdResetPeak = false;
volatile bool cmdToggleRec = false;

// ==========================================
// 3. PSRAM CACHE PRO CSV SOUBORY Z SD KARTY
// ==========================================
struct PsramDeleter { void operator()(uint8_t *p) const { free(p); } };
using SharedBuf = std::shared_ptr<uint8_t>;

String    psramCacheFile = "";
SharedBuf psramCacheBuf;
size_t    psramCacheLen  = 0;
bool      psramAktivni   = false;
uint32_t  aktivniSpiHz   = 0;

void zneplatniCache(const String &nazev = "")
{
  if (!cacheMutex) return;
  if (xSemaphoreTake(cacheMutex, pdMS_TO_TICKS(200)) == pdTRUE)
  {
    if (nazev.isEmpty() || psramCacheFile == nazev)
    {
      psramCacheFile = "";
      psramCacheBuf.reset();
      psramCacheLen = 0;
    }
    xSemaphoreGive(cacheMutex);
  }
}

bool nactiSouborDoPameti(const String &nazev, SharedBuf &outBuf, size_t &outLen, bool pouzitCache)
{
  if (pouzitCache && cacheMutex && xSemaphoreTake(cacheMutex, pdMS_TO_TICKS(100)) == pdTRUE)
  {
    if (psramCacheFile == nazev && psramCacheBuf && psramCacheLen > 0)
    {
      outBuf = psramCacheBuf;
      outLen = psramCacheLen;
      xSemaphoreGive(cacheMutex);
      return true;
    }
    xSemaphoreGive(cacheMutex);
  }

  if (!sdMutex || xSemaphoreTake(sdMutex, pdMS_TO_TICKS(1500)) != pdTRUE) return false;
  File f = SD.open(nazev, FILE_READ);
  if (!f)
  {
    xSemaphoreGive(sdMutex);
    return false;
  }

  size_t sz = f.size();
  const size_t maxLimit = psramAktivni ? (2 * 1024 * 1024) : (96 * 1024);
  if (sz == 0 || sz > maxLimit)
  {
    f.close();
    xSemaphoreGive(sdMutex);
    return false;
  }

  uint8_t *raw = psramAktivni ? (uint8_t *)ps_malloc(sz) : (uint8_t *)malloc(sz);
  if (!raw)
  {
    f.close();
    xSemaphoreGive(sdMutex);
    return false;
  }

  size_t nacteno = f.read(raw, sz);
  f.close();
  xSemaphoreGive(sdMutex);

  if (nacteno == 0) { free(raw); return false; }

  SharedBuf buf(raw, PsramDeleter());
  outBuf = buf;
  outLen = nacteno;

  if (pouzitCache && cacheMutex && xSemaphoreTake(cacheMutex, pdMS_TO_TICKS(100)) == pdTRUE)
  {
    psramCacheFile = nazev;
    psramCacheBuf  = buf;
    psramCacheLen  = nacteno;
    xSemaphoreGive(cacheMutex);
  }
  return true;
}

// ==========================================
// 4. AKCELEROMETR, GPS UBX A FÚZE RYCHLOSTI
// ==========================================
Adafruit_MPU6050 mpu;
bool  mpuPripojeno = false;
float offsetX = 0.0f, offsetY = 0.0f, offsetZ = 0.0f;
float filtGX = 0.0f, filtGY = 0.0f, filtGZ = 0.0f;
float gX = 0.0f, gY = 0.0f, gZ = 0.0f, gTotal = 0.0f;
float peakGX = 0.0f, peakGY = 0.0f, peakGTotal = 0.0f;
float secPeakG = 0.0f, secPeakGX = 0.0f, secPeakGY = 0.0f;

// GPS stav a diagnostika obnovovací frekvence
uint32_t gpsBaudAktivni = 9600;
float    gpsAktualniHz  = 0.0f;
uint16_t gpsTickPocitadlo = 0;
unsigned long gpsHzOknoMs = 0;

float gpsRychlost       = 0.0f;
float fuzovanaRychlost  = 0.0f;
float dynBiasY          = 0.0f;
float aktualni_rychlost = 0.0f;
float aktualni_vyska    = 0.0f;
bool  vyskaPlatna       = false;
int   pocet_satelitu    = 0;
unsigned long posledniGpsFixMs   = 0;
unsigned long klidOdMs           = 0;
unsigned long posledniGpsSpeedMs = 0;
float         minulaGpsRychlost  = 0.0f;

// ==========================================
// 5. TELEMETRIE, REŽIMY, VÝSLEDKY A SD FRONTY
// ==========================================
enum RezimMereni { REZIM_0_100, REZIM_0_200, REZIM_1_8, REZIM_1_4, REZIM_PRUZNE };
const char *NAZVY_REZIMU[] = { "0-100", "0-200", "1/8 mi", "1/4 mi", "Pruzne" };
RezimMereni aktualniRezim = REZIM_0_100;

enum OledObrazovka { OBR_JIZDA, OBR_INFO, OBR_TITULKY };
OledObrazovka obrazovka = OBR_JIZDA;

struct VysledkyJizdy {
  char  rezim[10];
  float t0_100, t60_100, t80_120, t100_200, t0_200;
  float t1_8, trap1_8, t1_4, trap1_4;
  float maxKmh, peakG;
};

VysledkyJizdy aktVysl;
VysledkyJizdy posledniVysl;
bool maPosledniVysl = false;

bool  beziMereni = false, maPevnyStart = false;
float tStart0 = -1.0f, t60 = -1.0f, t80 = -1.0f, t100 = -1.0f;
float ujetaVzdalenost = 0.0f;

bool   maPrevVzorek = false, maPrevPolohu = false;
float  prevCasS = 0.0f, prevRychlost = 0.0f;
double prevLat = 0.0, prevLon = 0.0;

// Filmové titulky na OLED
const int POCET_RADKU_TITULKU = 11;
char radkyTitulku[POCET_RADKU_TITULKU][24];
int  titulkyY = SCREEN_HEIGHT;
unsigned long posledniScrollMs = 0;

// SD karta + neblokující kruhový buffer bodů trasy (Core 1 nikdy nečeká na SPI)
bool   sdPripojeno = false;
volatile bool nahravam = false;
String aktualniSoubor = "";
unsigned long casStartuZaznamu = 0;
unsigned long posledniLog = 0;
unsigned long pocetBoduZaznamu = 0;

struct LogBod {
  unsigned long casMs;
  double lat, lon;
  float speed, peakG, peakGx, peakGy, gz, alt;
  bool altOk;
};

const int LOG_BUF_CAP = 32;
LogBod logBuf[LOG_BUF_CAP];
int    logBufHead = 0, logBufTail = 0;

// Snímek telemetrie pro bezpečný přenos Core 1 -> Core 0
struct TelemSnapshot {
  char  mode[10];
  float speed, gpsSpeed, timeSec, alt, gpsHz;
  int   satellites;
  bool  gpsFix, altOk, sdOk, recording, psramOk;
  float gx, gy, gz, gtotal, peakG;
  VysledkyJizdy vysl;
  char  status[24];
  char  recFile[28];
  unsigned long recPoints;
};
TelemSnapshot sdilenySnimek;

// Časovače (50 Hz IMU/fúze, 25 Hz vyhodnocení sprintů, 5 Hz OLED, 1 Hz SD)
const unsigned long INTERVAL_MPU_MS    = 20;   // 50 Hz
const unsigned long INTERVAL_SPRINT_MS = 40;   // 25 Hz
const unsigned long INTERVAL_OLED_MS   = 200;  // 5 Hz
const unsigned long INTERVAL_SCROLL_MS = 55;   // ~18 FPS
const unsigned long INTERVAL_LOG_MS    = 1000; // 1 Hz
const unsigned long INTERVAL_SSE_MS    = 100;  // 10 Hz push na web
const unsigned long INTERVAL_SERIAL_MS = 1000;

// ==========================================
// 6. OBSLUHA TLAČÍTEK (DEBOUNCE + KRÁTKÝ/DLOUHÝ)
// ==========================================
struct Tlacitko {
  uint8_t pin;
  bool posledniCteni, stabilniStav;
  unsigned long casZmeny, casStisku;
  bool dlouhyVyvolan;
};

Tlacitko btnEnter = { BTN_ENTER_PIN, BTN_KLID, BTN_KLID, 0, 0, false };
Tlacitko btnMode  = { BTN_MODE_PIN,  BTN_KLID, BTN_KLID, 0, 0, false };
Tlacitko btnRec   = { BTN_REC_PIN,   BTN_KLID, BTN_KLID, 0, 0, false };

uint8_t zkontrolujTlacitko(Tlacitko &b)
{
  bool cteni = digitalRead(b.pin);
  unsigned long ted = millis();
  if (cteni != b.posledniCteni) { b.casZmeny = ted; b.posledniCteni = cteni; }
  if ((ted - b.casZmeny) > 45)
  {
    if (cteni != b.stabilniStav)
    {
      b.stabilniStav = cteni;
      if (b.stabilniStav == BTN_STISK) { b.casStisku = ted; b.dlouhyVyvolan = false; }
      else if (!b.dlouhyVyvolan) return 1;
    }
    else if (b.stabilniStav == BTN_STISK && !b.dlouhyVyvolan && (ted - b.casStisku >= 1200))
    {
      b.dlouhyVyvolan = true;
      return 2;
    }
  }
  return 0;
}

// ==========================================
// 7. HTML ŠABLONY V PROGMEM (SSE + CANVAS MAPA)
// ==========================================
const char HTML_ROOT[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="cs"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>RaceBox Telemetrie</title><style>
body{font-family:sans-serif;background:#0f1115;color:#fff;text-align:center;padding:14px;margin:0;}
.card{background:#1a1d24;border-radius:16px;padding:20px;max-width:360px;margin:auto;box-shadow:0 8px 24px rgba(0,0,0,.45);}
.speed{font-size:62px;color:#00e676;font-weight:bold;line-height:1.05;}
.time-val{font-size:28px;color:#29b6f6;font-weight:bold;}
.box{margin:12px 0;padding:12px;background:#13151b;border-radius:10px;font-size:13px;line-height:1.6;}
.gval{color:#ffb300;font-weight:bold;}.zval{color:#8a909d;font-weight:bold;}.pval{color:#ff5252;font-weight:bold;}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:6px;text-align:left;margin-top:8px;font-size:12px;}
.grid div{background:#1a1d24;padding:6px 8px;border-radius:6px;}
.grid b{color:#29b6f6;float:right;}
canvas{display:block;margin:8px auto 10px auto;background:#0f1115;border-radius:50%;}
.btns{display:flex;gap:8px;justify-content:center;margin-top:8px;}
button,a.btn{background:#262b35;color:#fff;border:1px solid #3a4150;border-radius:8px;padding:9px 11px;font-size:13px;cursor:pointer;flex:1;text-decoration:none;display:inline-block;box-sizing:border-box;font-weight:600;}
button:active,a.btn:active{background:#3a4150;}
.btn-rec{background:#b71c1c;border-color:#e53935;}.btn-stop{background:#2e7d32;border-color:#43a047;}
.btn-map{background:#1565c0;border-color:#1e88e5;width:100%;margin-top:8px;}
.meta{font-size:12px;color:#8a909d;margin-top:8px;line-height:1.5;}
</style></head><body>
<div class="card">
  <div>RYCHLOST (<span id="modeLbl">0-100</span>)</div>
  <div id="spd" class="speed">0.0</div><div>km/h</div>
  <div id="stat" style="margin:6px 0;color:#ffb300;font-weight:bold;">Čekám na rozjezd</div>
  <div id="timer" class="time-val">0.00 s</div>

  <div class="box">
    <div>POSLEDNÍ VÝSLEDKY</div>
    <div class="grid">
      <div>0-100 <b id="r0100">--</b></div><div>60-100 <b id="r60100">--</b></div>
      <div>80-120 <b id="r80120">--</b></div><div>100-200 <b id="r100200">--</b></div>
      <div>0-200 <b id="r0200">--</b></div><div>1/8 mi <b id="r18">--</b></div>
      <div>1/4 mi <b id="r14">--</b></div><div>Max <b id="rmax">--</b></div>
    </div>
    <div class="btns"><button onclick="stahniVysledky()">Stáhnout vysledky.csv</button></div>
  </div>

  <div class="box">
    <div id="sdStatus">SD karta: kontroluji...</div>
    <div class="btns"><button id="recBtn" class="btn-rec" onclick="prepniZaznam()">Start záznamu</button></div>
    <a class="btn btn-map" href="/map" onclick="zavriSse()">Otevřít mapu jízd (/map)</a>
  </div>

  <div class="box">
    <div>G-METER (MAX 1.5 G)</div>
    <canvas id="gmeter" width="180" height="180"></canvas>
    X: <span id="gx" class="gval">0.00</span> | Y: <span id="gy" class="gval">0.00</span> | Z: <span id="gz" class="zval">0.00</span> G<br>
    Celkem: <span id="gt" class="gval">0.00</span> G &nbsp;|&nbsp; Peak: <span id="pg" class="pval">0.00</span> G
    <div class="btns">
      <button onclick="kalibruj()">Vynulovat G</button>
      <button onclick="resetPeak()">Reset Peak</button>
    </div>
  </div>
  <div class="meta">
    <div id="sat">Satelity: 0</div>
    <div id="alt">Výška: -- m n. m. | GPS: 0.0 Hz</div>
    <div id="staIp"></div>
  </div>
</div>
<script>
const canvas=document.getElementById('gmeter'),ctx=canvas.getContext('2d');
const cx=canvas.width/2,cy=canvas.height/2,maxG=1.5,maxR=76,stopa=[];
let es=null;
const fmt=v=>(v!==null&&v>=0)?v.toFixed(2)+'s':'--';
function nakresliGmeter(gx,gy){
  ctx.clearRect(0,0,canvas.width,canvas.height);
  [0.5,1.0,1.5].forEach(g=>{
    const r=(g/maxG)*maxR;ctx.beginPath();ctx.arc(cx,cy,r,0,Math.PI*2);
    ctx.strokeStyle=(g===1.0)?'#3a4150':'#232833';ctx.lineWidth=(g===1.0)?1.5:1;ctx.stroke();
  });
  ctx.beginPath();ctx.moveTo(cx-maxR,cy);ctx.lineTo(cx+maxR,cy);
  ctx.moveTo(cx,cy-maxR);ctx.lineTo(cx,cy+maxR);ctx.strokeStyle='#232833';ctx.stroke();
  const mag=Math.hypot(gx,gy);
  let px=gx,py=gy;if(mag>maxG){px=(gx/mag)*maxG;py=(gy/mag)*maxG;}
  const x=cx+(px/maxG)*maxR,y=cy-(py/maxG)*maxR;
  stopa.push({x,y});if(stopa.length>8)stopa.shift();
  stopa.forEach((p,i)=>{
    ctx.beginPath();ctx.arc(p.x,p.y,2+(i/stopa.length)*3,0,Math.PI*2);
    ctx.fillStyle='rgba(255,179,0,'+((i+1)/stopa.length*0.35)+')';ctx.fill();
  });
  ctx.beginPath();ctx.arc(x,y,6,0,Math.PI*2);
  ctx.fillStyle=(mag>0.65)?'#ff5252':(mag>0.35?'#ffb300':'#00e676');ctx.fill();
}
function vykresliData(d){
  document.getElementById('modeLbl').innerText=d.mode;
  document.getElementById('spd').innerText=d.speed.toFixed(1);
  document.getElementById('stat').innerText=d.status;
  document.getElementById('timer').innerText=d.time.toFixed(2)+' s';
  document.getElementById('sat').innerText='Satelity: '+d.satellites+(d.gps_fix?' (FIX OK)':' (čekám na signál)');
  document.getElementById('alt').innerText='Výška: '+(d.alt_ok?d.alt.toFixed(0)+' m n. m.':'-- m')+' | GPS: '+d.gps_hz.toFixed(1)+' Hz';
  document.getElementById('gx').innerText=d.gx.toFixed(2);
  document.getElementById('gy').innerText=d.gy.toFixed(2);
  document.getElementById('gz').innerText=d.gz.toFixed(2);
  document.getElementById('gt').innerText=d.gtotal.toFixed(2);
  document.getElementById('pg').innerText=d.peak_g.toFixed(2);
  document.getElementById('r0100').innerText=fmt(d.r0_100);
  document.getElementById('r60100').innerText=fmt(d.r60_100);
  document.getElementById('r80120').innerText=fmt(d.r80_120);
  document.getElementById('r100200').innerText=fmt(d.r100_200);
  document.getElementById('r0200').innerText=fmt(d.r0_200);
  document.getElementById('r18').innerText=fmt(d.r1_8);
  document.getElementById('r14').innerText=fmt(d.r1_4);
  document.getElementById('rmax').innerText=d.rmax>0?d.rmax.toFixed(0)+' km/h':'--';
  const recBtn=document.getElementById('recBtn'),sdEl=document.getElementById('sdStatus');
  if(!d.sd_ok){sdEl.innerText='SD karta: NEPRIPOJENA';recBtn.disabled=true;recBtn.innerText='SD nedostupná';}
  else if(d.recording){sdEl.innerHTML='<span style="color:#ff5252;font-weight:bold;">● NAHRÁVÁM</span> '+d.rec_file+' ('+d.rec_points+' bodů)';recBtn.disabled=false;recBtn.className='btn-stop';recBtn.innerText='Zastavit záznam';}
  else{sdEl.innerText='SD karta: Připravena';recBtn.disabled=false;recBtn.className='btn-rec';recBtn.innerText='Start záznamu';}
  document.getElementById('staIp').innerText=d.sta_ip?('Wi-Fi síť: http://'+d.sta_ip+'/map'):'';
  nakresliGmeter(d.gx,d.gy);
}
function zavriSse(){if(es){es.close();es=null;}}
function spustSse(){
  zavriSse();
  fetch('/api/telemetry').then(r=>r.json()).then(vykresliData).catch(()=>{});
  es=new EventSource('/events');
  es.addEventListener('telemetry',e=>{try{vykresliData(JSON.parse(e.data));}catch(_){}});
}
window.addEventListener('pagehide',zavriSse);
window.addEventListener('beforeunload',zavriSse);
nakresliGmeter(0,0);spustSse();
function kalibruj(){fetch('/api/calibrate',{method:'POST'});}
function resetPeak(){fetch('/api/reset-peak',{method:'POST'});}
function prepniZaznam(){fetch('/api/record/toggle',{method:'POST'});}
async function stahniVysledky(){
  try{
    const r=await fetch('/api/results');
    if(!r.ok){alert(await r.text());return;}
    const url=URL.createObjectURL(await r.blob());
    const a=document.createElement('a');a.href=url;a.download='vysledky.csv';
    document.body.appendChild(a);a.click();a.remove();URL.revokeObjectURL(url);
  }catch(e){alert('Nepodarilo se stahnout vysledky.csv.');}
}
</script></body></html>
)rawliteral";

const char HTML_MAP[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="cs"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>RaceBox – Mapa jízd</title>
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css">
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
<style>
body{font-family:sans-serif;background:#0f1115;color:#fff;margin:0;padding:12px;}
.wrap{max-width:960px;margin:auto;}
.top{display:flex;flex-wrap:wrap;gap:8px;align-items:center;background:#1a1d24;padding:12px;border-radius:12px;margin-bottom:10px;}
select,button,a.btn{background:#262b35;color:#fff;border:1px solid #3a4150;border-radius:8px;padding:8px 12px;font-size:13px;cursor:pointer;text-decoration:none;}
button:disabled{opacity:.55;cursor:wait;}
select{flex:1;min-width:150px;}
.btn-primary{background:#1565c0;border-color:#1e88e5;}.btn-city{background:#2e7d32;border-color:#43a047;}.btn-danger{background:#8e1b1b;border-color:#c62828;}
.map-box{position:relative;height:58vh;min-height:340px;background:#13151b;border-radius:12px;overflow:hidden;border:1px solid #262b35;}
#leafletMap{width:100%;height:100%;}#offlineCanvas{width:100%;height:100%;display:none;}
.banner{font-size:12px;color:#ffb300;background:#1a1d24;padding:8px 12px;border-radius:8px;margin-bottom:10px;display:none;}
.stats{display:grid;grid-template-columns:repeat(auto-fit,minmax(125px,1fr));gap:8px;margin-top:10px;}
.stat-card{background:#1a1d24;padding:10px;border-radius:10px;text-align:center;}
.stat-lbl{font-size:11px;color:#8a909d;text-transform:uppercase;}.stat-val{font-size:18px;font-weight:bold;margin-top:3px;}
.legend{display:flex;flex-wrap:wrap;gap:14px;justify-content:center;font-size:12px;color:#ccc;margin-top:10px;}
.dot{display:inline-block;width:11px;height:11px;border-radius:50%;margin-right:5px;vertical-align:middle;}
.panel{background:#1a1d24;border-radius:12px;padding:12px;margin-top:10px;border:1px solid #262b35;}
.panel-title{font-size:12px;color:#8a909d;text-transform:uppercase;margin-bottom:8px;display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap;}
#altCanvas{width:100%;height:150px;display:block;background:#13151b;border-radius:8px;}
.city-row{margin:7px 0;font-size:13px;}.city-head{display:flex;justify-content:space-between;margin-bottom:3px;gap:8px;}
.city-bar-bg{height:8px;background:#13151b;border-radius:4px;overflow:hidden;}.city-bar{height:100%;border-radius:4px;}
.mapy-logo{position:absolute;left:10px;bottom:10px;z-index:1000;background:rgba(255,255,255,.88);padding:2px 6px;border-radius:4px;font-size:11px;font-weight:bold;color:#111;text-decoration:none;display:none;}
</style></head><body>
<div class="wrap">
  <div class="top">
    <a class="btn" href="/" onclick="zrusDotazy()">← Telemetrie</a>
    <select id="runSelect" onchange="nactiVybranouJizdu()"></select>
    <button class="btn-primary" onclick="nactiVybranouJizdu(true)">Zobrazit</button>
    <button class="btn-city" id="cityBtn" onclick="nactiHraniceObci()">Hranice obcí</button>
    <button onclick="stahniCsv()">CSV</button>
    <button onclick="vytvorDemo()">Demo trasa</button>
    <button onclick="prepniRezim()" id="modeBtn">Offline plátno</button>
    <button class="btn-danger" onclick="smazJizdu()">Smazat</button>
  </div>
  <div id="infoBanner" class="banner"></div>
  <div class="map-box">
    <div id="leafletMap"></div><canvas id="offlineCanvas"></canvas>
    <a id="mapyLogo" class="mapy-logo" href="https://mapy.com" target="_blank">Mapy.com</a>
  </div>
  <div class="legend">
    <span><i class="dot" style="background:#00e676"></i>Normální (&lt; 0.35 G)</span>
    <span><i class="dot" style="background:#ffb300"></i>Střední (0.35–0.65 G)</span>
    <span><i class="dot" style="background:#ff5252"></i>Ostrá zatáčka / brzdění (&gt; 0.65 G)</span>
  </div>
  <div class="stats">
    <div class="stat-card"><div class="stat-lbl">Délka trasy</div><div id="stDist" class="stat-val" style="color:#29b6f6">--</div></div>
    <div class="stat-card"><div class="stat-lbl">Max rychlost</div><div id="stMaxSpd" class="stat-val" style="color:#00e676">--</div></div>
    <div class="stat-card"><div class="stat-lbl">Max přetížení</div><div id="stMaxG" class="stat-val" style="color:#ff5252">--</div></div>
    <div class="stat-card"><div class="stat-lbl">Ostré manévry</div><div id="stRed" class="stat-val" style="color:#ffb300">--</div></div>
    <div class="stat-card"><div class="stat-lbl">Nastoupáno</div><div id="stAsc" class="stat-val" style="color:#66bb6a">--</div></div>
    <div class="stat-card"><div class="stat-lbl">Naklesáno</div><div id="stDesc" class="stat-val" style="color:#ef5350">--</div></div>
    <div class="stat-card"><div class="stat-lbl">Výška min / max</div><div id="stAltMm" class="stat-val" style="color:#b39ddb">--</div></div>
  </div>
  <div class="panel">
    <div class="panel-title"><span>Výškový profil trasy</span><span id="altNote" style="color:#ccc;text-transform:none;"></span></div>
    <canvas id="altCanvas"></canvas>
  </div>
  <div class="panel" id="cityBox" style="display:none;">
    <div class="panel-title"><span>Projeté obce a města (podle ujeté vzdálenosti)</span><span style="color:#8a909d;text-transform:none;">Zdroj: OpenStreetMap Overpass API</span></div>
    <div id="cityList"></div>
  </div>
</div>
<script>
let mapyApiKey='',leafletMap=null,trackLayer=null,cityLayer=null,pouzitOffline=false,aktualniBody=[];
let runCtrl=null,cityCtrl=null;
const trasyCache=new Map();
const BARVY_OBCI=['#42a5f5','#ab47bc','#26a69a','#ffa726','#ec407a','#7e57c2','#66bb6a','#29b6f6','#ff7043','#8d6e63'];
const escHtml=s=>String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;');
function zrusDotazy(){if(runCtrl){runCtrl.abort();runCtrl=null;}if(cityCtrl){cityCtrl.abort();cityCtrl=null;}}
window.addEventListener('beforeunload',zrusDotazy);
function barvaPodleG(g){return g>=0.65?'#ff5252':(g>=0.35?'#ffb300':'#00e676');}
function klasifikujManevr(p){
  if(p.g<0.35)return'Normální jízda';
  const ostry=p.g>=0.65;
  if(Math.abs(p.gx)>=Math.abs(p.gy))return ostry?'Ostrá zatáčka':'Svižná zatáčka';
  return p.gy<0?(ostry?'Prudké brzdění':'Silnější brzdění'):(ostry?'Prudké zrychlení':'Svižné zrychlení');
}
function zobrazBanner(text){const b=document.getElementById('infoBanner');b.style.display=text?'block':'none';b.innerText=text||'';}
function vzdalenostM(lat1,lon1,lat2,lon2){
  const R=6371000,rad=Math.PI/180,dLat=(lat2-lat1)*rad,dLon=(lon2-lon1)*rad;
  const a=Math.sin(dLat/2)**2+Math.cos(lat1*rad)*Math.cos(lat2*rad)*Math.sin(dLon/2)**2;
  return 2*R*Math.atan2(Math.sqrt(a),Math.sqrt(1-a));
}
function inicializujMapu(){
  const maLeaflet=(typeof L!=='undefined'),maKlic=(mapyApiKey&&mapyApiKey.length>10);
  if(!maLeaflet||!maKlic||pouzitOffline){
    document.getElementById('leafletMap').style.display='none';
    document.getElementById('mapyLogo').style.display='none';
    document.getElementById('offlineCanvas').style.display='block';
    document.getElementById('modeBtn').innerText='Mapy.com';
    zobrazBanner(!maLeaflet?'Offline režim (bez internetu).':(!maKlic?'Chybí MAPY_API_KEY.':'Offline plátno.'));
    return;
  }
  document.getElementById('offlineCanvas').style.display='none';
  document.getElementById('leafletMap').style.display='block';
  document.getElementById('mapyLogo').style.display='block';
  document.getElementById('modeBtn').innerText='Offline plátno';
  if(!leafletMap){
    leafletMap=L.map('leafletMap',{preferCanvas:true}).setView([49.9387,17.9026],14);
    L.tileLayer('https://api.mapy.com/v1/maptiles/basic/256/{z}/{x}/{y}?apikey='+encodeURIComponent(mapyApiKey),{
      minZoom:0,maxZoom:19,attribution:'&copy; Seznam.cz a.s. a další'
    }).addTo(leafletMap);
    cityLayer=L.layerGroup().addTo(leafletMap);
    trackLayer=L.layerGroup().addTo(leafletMap);
    // Jediný rychlý click handler místo tisíců popupů v DOM
    leafletMap.on('click',ev=>{
      if(aktualniBody.length<2)return;
      const cPt=leafletMap.latLngToContainerPoint(ev.latlng);
      let best=null,bestD2=24*24;
      for(const p of aktualniBody){
        const pt=leafletMap.latLngToContainerPoint([p.lat,p.lon]);
        const dx=pt.x-cPt.x,dy=pt.y-cPt.y,d2=dx*dx+dy*dy;
        if(d2<bestD2){bestD2=d2;best=p;}
      }
      if(best){
        const altTxt=!isNaN(best.alt)?('<br>Výška: '+Math.round(best.alt)+' m n. m.'):'';
        L.popup().setLatLng([best.lat,best.lon])
          .setContent('<b>'+klasifikujManevr(best)+'</b><br>Rychlost: '+best.speed.toFixed(1)+' km/h<br>Peak G: '+best.g.toFixed(2)+' G'+altTxt)
          .openOn(leafletMap);
      }
    });
  }
  setTimeout(()=>leafletMap.invalidateSize(),80);
}
function spocitejVysku(body){
  const platne=[];let cumDist=0;
  for(let i=0;i<body.length;i++){
    if(i>0)cumDist+=vzdalenostM(body[i-1].lat,body[i-1].lon,body[i].lat,body[i].lon);
    if(!isNaN(body[i].alt))platne.push({distKm:cumDist/1000,alt:body[i].alt});
  }
  if(platne.length<2)return{ok:false,celkemKm:cumDist/1000,body:[]};
  const vyhl=platne.map((_,idx)=>{
    let sum=0,cnt=0;
    for(let k=Math.max(0,idx-2);k<=Math.min(platne.length-1,idx+2);k++){sum+=platne[k].alt;cnt++;}
    return{distKm:platne[idx].distKm,alt:sum/cnt};
  });
  const PRAH=3.5;let ref=vyhl[0].alt,asc=0,desc=0,minA=vyhl[0].alt,maxA=vyhl[0].alt;
  for(const p of vyhl){
    if(p.alt<minA)minA=p.alt;if(p.alt>maxA)maxA=p.alt;
    if(p.alt-ref>=PRAH){asc+=(p.alt-ref);ref=p.alt;}
    else if(ref-p.alt>=PRAH){desc+=(ref-p.alt);ref=p.alt;}
  }
  return{ok:true,celkemKm:cumDist/1000,asc,desc,minA,maxA,body:vyhl};
}
function vykresliVyskovyProfil(v){
  const c=document.getElementById('altCanvas');
  c.width=c.clientWidth||600;c.height=c.clientHeight||150;
  const ctx=c.getContext('2d');ctx.clearRect(0,0,c.width,c.height);
  if(!v.ok||v.body.length<2){
    document.getElementById('altNote').innerText='Starší záznam bez výškových dat';
    ctx.fillStyle='#6c7382';ctx.font='13px sans-serif';ctx.textAlign='center';
    ctx.fillText('Tato jízda neobsahuje sloupec nadmořské výšky (alt).',c.width/2,c.height/2);
    return;
  }
  document.getElementById('altNote').innerText='Klouzavý průměr (5 bodů), hystereze 3,5 m';
  const padL=48,padR=16,padT=16,padB=24,w=c.width-padL-padR,h=c.height-padT-padB;
  const minY=Math.floor(v.minA-5),maxY=Math.ceil(v.maxA+5),spanY=Math.max(maxY-minY,10);
  const maxX=Math.max(v.body[v.body.length-1].distKm,0.01);
  const toX=d=>padL+(d/maxX)*w,toY=a=>padT+h-((a-minY)/spanY)*h;
  ctx.strokeStyle='#232833';ctx.lineWidth=1;ctx.fillStyle='#8a909d';ctx.font='11px sans-serif';ctx.textAlign='right';
  for(let i=0;i<=3;i++){
    const val=minY+(spanY*i)/3,y=toY(val);
    ctx.beginPath();ctx.moveTo(padL,y);ctx.lineTo(padL+w,y);ctx.stroke();
    ctx.fillText(Math.round(val)+' m',padL-6,y+4);
  }
  ctx.textAlign='center';
  for(let i=0;i<=4;i++){const km=(maxX*i)/4;ctx.fillText(km.toFixed(1)+' km',toX(km),c.height-6);}
  const grad=ctx.createLinearGradient(0,padT,0,padT+h);
  grad.addColorStop(0,'rgba(41,182,246,.42)');grad.addColorStop(1,'rgba(41,182,246,.03)');
  ctx.beginPath();ctx.moveTo(toX(v.body[0].distKm),padT+h);
  for(const p of v.body)ctx.lineTo(toX(p.distKm),toY(p.alt));
  ctx.lineTo(toX(v.body[v.body.length-1].distKm),padT+h);ctx.closePath();ctx.fillStyle=grad;ctx.fill();
  ctx.beginPath();
  v.body.forEach((p,i)=>{const x=toX(p.distKm),y=toY(p.alt);if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);});
  ctx.strokeStyle='#29b6f6';ctx.lineWidth=2.2;ctx.stroke();
}
function vykresliBody(body){
  aktualniBody=body;inicializujMapu();
  if(cityLayer)cityLayer.clearLayers();
  document.getElementById('cityBox').style.display='none';
  let maxSpd=0,maxG=0,redCnt=0;
  body.forEach(p=>{if(p.speed>maxSpd)maxSpd=p.speed;if(p.g>maxG)maxG=p.g;if(p.g>=0.65)redCnt++;});
  const vyska=spocitejVysku(body);
  document.getElementById('stDist').innerText=body.length>1?vyska.celkemKm.toFixed(2)+' km':'--';
  document.getElementById('stMaxSpd').innerText=body.length?maxSpd.toFixed(1)+' km/h':'--';
  document.getElementById('stMaxG').innerText=body.length?maxG.toFixed(2)+' G':'--';
  document.getElementById('stRed').innerText=body.length?redCnt:'--';
  document.getElementById('stAsc').innerText=vyska.ok?'+'+Math.round(vyska.asc)+' m':'--';
  document.getElementById('stDesc').innerText=vyska.ok?'-'+Math.round(vyska.desc)+' m':'--';
  document.getElementById('stAltMm').innerText=vyska.ok?(Math.round(vyska.minA)+' / '+Math.round(vyska.maxA)+' m'):'--';
  vykresliVyskovyProfil(vyska);
  if(body.length<2)return;
  if(document.getElementById('leafletMap').style.display!=='none'&&leafletMap){
    zobrazBanner('');
    trackLayer.clearLayers();
    let minLat=90,maxLat=-90,minLon=180,maxLon=-180;
    // Sloučení souvislých bodů stejné barvy do jedné polyčáry (Canvas renderer)
    let curCol=barvaPodleG(body[1].g),seg=[[body[0].lat,body[0].lon]];
    for(let i=1;i<body.length;i++){
      const p=body[i],col=barvaPodleG(p.g);
      if(p.lat<minLat)minLat=p.lat;if(p.lat>maxLat)maxLat=p.lat;
      if(p.lon<minLon)minLon=p.lon;if(p.lon>maxLon)maxLon=p.lon;
      if(col!==curCol){
        L.polyline(seg,{color:curCol,weight:6,opacity:.92,interactive:false}).addTo(trackLayer);
        seg=[[body[i-1].lat,body[i-1].lon],[p.lat,p.lon]];curCol=col;
      }else{seg.push([p.lat,p.lon]);}
    }
    if(seg.length>=2)L.polyline(seg,{color:curCol,weight:6,opacity:.92,interactive:false}).addTo(trackLayer);
    L.circleMarker([body[0].lat,body[0].lon],{radius:7,color:'#fff',fillColor:'#00e676',fillOpacity:1}).bindPopup('Start').addTo(trackLayer);
    const l=body[body.length-1];
    L.circleMarker([l.lat,l.lon],{radius:7,color:'#fff',fillColor:'#29b6f6',fillOpacity:1}).bindPopup('Cíl').addTo(trackLayer);
    leafletMap.fitBounds([[minLat,minLon],[maxLat,maxLon]],{padding:[30,30]});
  }else{
    const c=document.getElementById('offlineCanvas');
    c.width=c.clientWidth||600;c.height=c.clientHeight||340;
    const ctx=c.getContext('2d');ctx.clearRect(0,0,c.width,c.height);
    let minLat=90,maxLat=-90,minLon=180,maxLon=-180;
    body.forEach(p=>{minLat=Math.min(minLat,p.lat);maxLat=Math.max(maxLat,p.lat);minLon=Math.min(minLon,p.lon);maxLon=Math.max(maxLon,p.lon);});
    const cosLat=Math.cos(((minLat+maxLat)/2)*Math.PI/180);
    const spanX=Math.max((maxLon-minLon)*cosLat,.0001),spanY=Math.max(maxLat-minLat,.0001);
    const pad=36,scale=Math.min((c.width-2*pad)/spanX,(c.height-2*pad)/spanY);
    const offX=(c.width-spanX*scale)/2,offY=(c.height-spanY*scale)/2;
    const toXY=p=>({x:offX+(p.lon-minLon)*cosLat*scale,y:c.height-(offY+(p.lat-minLat)*scale)});
    ctx.lineWidth=5;ctx.lineCap='round';
    for(let i=1;i<body.length;i++){
      const p1=toXY(body[i-1]),p2=toXY(body[i]);
      ctx.beginPath();ctx.moveTo(p1.x,p1.y);ctx.lineTo(p2.x,p2.y);ctx.strokeStyle=barvaPodleG(body[i].g);ctx.stroke();
    }
  }
}
function stejneBody(a,b){return Math.abs(a[0]-b[0])<1e-5&&Math.abs(a[1]-b[1])<1e-5;}
function poskladejRingy(wayList){
  const zbyva=wayList.map(w=>w.slice()),ringy=[];
  while(zbyva.length>0){
    let ring=zbyva.shift(),zmena=true;
    while(zmena&&!stejneBody(ring[0],ring[ring.length-1])){
      zmena=false;
      for(let i=0;i<zbyva.length;i++){
        const w=zbyva[i],konec=ring[ring.length-1],start=ring[0];
        if(stejneBody(konec,w[0])){ring=ring.concat(w.slice(1));zbyva.splice(i,1);zmena=true;break;}
        if(stejneBody(konec,w[w.length-1])){ring=ring.concat(w.slice(0,-1).reverse());zbyva.splice(i,1);zmena=true;break;}
        if(stejneBody(start,w[w.length-1])){ring=w.slice(0,-1).concat(ring);zbyva.splice(i,1);zmena=true;break;}
        if(stejneBody(start,w[0])){ring=w.slice(1).reverse().concat(ring);zbyva.splice(i,1);zmena=true;break;}
      }
    }
    if(ring.length>=3)ringy.push(ring);
  }
  return ringy;
}
function bodVRingu(lat,lon,ring){
  let uvnitr=false;
  for(let i=0,j=ring.length-1;i<ring.length;j=i++){
    const yi=ring[i][0],xi=ring[i][1],yj=ring[j][0],xj=ring[j][1];
    if(((yi>lat)!==(yj>lat))&&(lon<((xj-xi)*(lat-yi))/((yj-yi)||1e-12)+xi))uvnitr=!uvnitr;
  }
  return uvnitr;
}
function bodVObci(lat,lon,obec){
  let vOuter=false;
  for(const r of obec.outers){if(bodVRingu(lat,lon,r)){vOuter=true;break;}}
  if(!vOuter)return false;
  for(const r of obec.inners){if(bodVRingu(lat,lon,r))return false;}
  return true;
}
async function nactiHraniceObci(){
  if(aktualniBody.length<2)return;
  if(typeof L==='undefined'){zobrazBanner('Pro načtení hranic obcí je potřeba připojení k internetu.');return;}
  if(cityCtrl)cityCtrl.abort();
  cityCtrl=new AbortController();
  const btn=document.getElementById('cityBtn');btn.disabled=true;btn.innerText='Načítám hranice...';
  zobrazBanner('Stahuji hranice obcí z OpenStreetMap Overpass API...');
  try{
    let minLat=90,maxLat=-90,minLon=180,maxLon=-180;
    for(const p of aktualniBody){
      if(p.lat<minLat)minLat=p.lat;if(p.lat>maxLat)maxLat=p.lat;
      if(p.lon<minLon)minLon=p.lon;if(p.lon>maxLon)maxLon=p.lon;
    }
    const pad=.004;
    const bbox=`${(minLat-pad).toFixed(5)},${(minLon-pad).toFixed(5)},${(maxLat+pad).toFixed(5)},${(maxLon+pad).toFixed(5)}`;
    const q=`[out:json][timeout:25];relation["boundary"="administrative"]["admin_level"="8"](${bbox});out geom;`;
    const r=await fetch('https://overpass-api.de/api/interpreter',{
      method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded;charset=UTF-8'},
      body:'data='+encodeURIComponent(q),signal:cityCtrl.signal
    });
    if(!r.ok)throw new Error('HTTP '+r.status);
    const data=await r.json(),obce=[];
    for(const el of(data.elements||[])){
      if(el.type!=='relation'||!el.members)continue;
      const jmeno=(el.tags&&el.tags.name)?el.tags.name:('Obec #'+el.id);
      const outWays=[],inWays=[];
      for(const m of el.members){
        if(m.type==='way'&&m.geometry&&m.geometry.length>=2){
          const pts=m.geometry.map(g=>[g.lat,g.lon]);
          if(m.role==='inner')inWays.push(pts);else outWays.push(pts);
        }
      }
      const outers=poskladejRingy(outWays),inners=poskladejRingy(inWays);
      if(outers.length)obce.push({jmeno,outers,inners,distM:0});
    }
    let celkemM=0,mimoM=0;
    for(let i=1;i<aktualniBody.length;i++){
      const a=aktualniBody[i-1],b=aktualniBody[i],d=vzdalenostM(a.lat,a.lon,b.lat,b.lon);
      if(d<=0)continue;celkemM+=d;
      const mLat=(a.lat+b.lat)/2,mLon=(a.lon+b.lon)/2;let nalezeno=false;
      for(const ob of obce){if(bodVObci(mLat,mLon,ob)){ob.distM+=d;nalezeno=true;break;}}
      if(!nalezeno)mimoM+=d;
    }
    const projete=obce.filter(o=>o.distM>0).sort((a,b)=>b.distM-a.distM);
    if(cityLayer&&document.getElementById('leafletMap').style.display!=='none'){
      cityLayer.clearLayers();
      projete.forEach((ob,idx)=>{
        const barva=BARVY_OBCI[idx%BARVY_OBCI.length];
        const pct=celkemM>0?(ob.distM/celkemM*100).toFixed(1):'0.0';
        const opts={color:barva,weight:2.5,dashArray:'6,5',fillColor:barva,fillOpacity:.14};
        const tip=escHtml(ob.jmeno)+' ('+pct+' %)';
        if(ob.outers.length===1&&ob.inners.length>0)
          L.polygon([ob.outers[0],...ob.inners],opts).bindTooltip(tip,{sticky:true}).addTo(cityLayer);
        else
          ob.outers.forEach(ring=>L.polygon(ring,opts).bindTooltip(tip,{sticky:true}).addTo(cityLayer));
      });
    }
    const listEl=document.getElementById('cityList');listEl.innerHTML='';
    if(!projete.length){
      listEl.innerHTML='<div style="color:#8a909d;font-size:13px;">Pro tuto oblast se nepodařilo přiřadit žádnou obec.</div>';
    }else{
      projete.forEach((ob,idx)=>{
        const barva=BARVY_OBCI[idx%BARVY_OBCI.length];
        const pct=celkemM>0?(ob.distM/celkemM*100):0;
        listEl.innerHTML+=`<div class="city-row"><div class="city-head"><b>${escHtml(ob.jmeno)}</b><span>${pct.toFixed(1)} % (${(ob.distM/1000).toFixed(2)} km)</span></div><div class="city-bar-bg"><div class="city-bar" style="width:${pct.toFixed(1)}%;background:${barva};"></div></div></div>`;
      });
      if(mimoM>10){
        const pct=celkemM>0?(mimoM/celkemM*100):0;
        listEl.innerHTML+=`<div class="city-row"><div class="city-head"><span style="color:#8a909d">Mimo načtené hranice</span><span>${pct.toFixed(1)} % (${(mimoM/1000).toFixed(2)} km)</span></div><div class="city-bar-bg"><div class="city-bar" style="width:${pct.toFixed(1)}%;background:#5a606d;"></div></div></div>`;
      }
    }
    document.getElementById('cityBox').style.display='block';zobrazBanner('');
  }catch(e){
    if(e.name!=='AbortError')zobrazBanner('Nepodařilo se načíst hranice obcí (Overpass API je zaneprázdněné nebo chybí internet).');
  }finally{btn.disabled=false;btn.innerText='Hranice obcí';}
}
function parsujCsv(text){
  const radky=text.trim().split(/\r?\n/),body=[];
  for(let i=1;i<radky.length;i++){
    const col=radky[i].split(',');if(col.length<5)continue;
    const lat=parseFloat(col[1]),lon=parseFloat(col[2]);
    const alt=(col.length>8&&col[8].trim()!=='')?parseFloat(col[8]):NaN;
    if(!isNaN(lat)&&!isNaN(lon)&&(lat!==0||lon!==0))
      body.push({lat,lon,speed:parseFloat(col[3])||0,g:parseFloat(col[4])||0,gx:parseFloat(col[5])||0,gy:parseFloat(col[6])||0,alt});
  }
  return body;
}
async function nactiSeznamJizd(){
  const d=await (await fetch('/api/runs')).json();mapyApiKey=d.apikey||'';
  const sel=document.getElementById('runSelect');sel.innerHTML='';
  if(!d.files||!d.files.length){sel.innerHTML='<option value="">Žádné jízdy</option>';inicializujMapu();return;}
  d.files.forEach(f=>{const o=document.createElement('option');o.value=f;o.innerText=f;sel.appendChild(o);});
  nactiVybranouJizdu();
}
async function nactiVybranouJizdu(force=false){
  const f=document.getElementById('runSelect').value;if(!f)return;
  if(cityCtrl){cityCtrl.abort();cityCtrl=null;}
  if(!force&&trasyCache.has(f)){vykresliBody(trasyCache.get(f));return;}
  if(runCtrl)runCtrl.abort();
  runCtrl=new AbortController();
  zobrazBanner('Načítám '+f+'...');
  try{
    const r=await fetch('/api/run?file='+encodeURIComponent(f),{signal:runCtrl.signal});
    if(!r.ok){zobrazBanner('Chyba načítání: '+await r.text());return;}
    const body=parsujCsv(await r.text());
    trasyCache.set(f,body);
    vykresliBody(body);
  }catch(e){if(e.name!=='AbortError')zobrazBanner('Chyba spojení s ESP32.');}
}
function stahniCsv(){const f=document.getElementById('runSelect').value;if(f)window.location.href='/api/run?file='+encodeURIComponent(f)+'&download=1';}
async function vytvorDemo(){
  await fetch('/api/demo',{method:'POST'});trasyCache.delete('/demo_trasa.csv');
  await nactiSeznamJizd();document.getElementById('runSelect').value='/demo_trasa.csv';nactiVybranouJizdu(true);
}
async function smazJizdu(){
  const f=document.getElementById('runSelect').value;
  if(f&&confirm('Smazat '+f+'?')){
    await fetch('/api/delete?file='+encodeURIComponent(f),{method:'POST'});
    trasyCache.delete(f);nactiSeznamJizd();
  }
}
function prepniRezim(){pouzitOffline=!pouzitOffline;vykresliBody(aktualniBody);}
nactiSeznamJizd();
</script></body></html>
)rawliteral";

// ==========================================
// 8. UBX KONFIGURACE GPS NEO-6M (5 HZ + AUTOMOTIVE)
// ==========================================
void posliUbx(const uint8_t *msg, size_t len)
{
  uint8_t ckA = 0, ckB = 0;
  GPS_Serial.write(0xB5);
  GPS_Serial.write(0x62);
  for (size_t i = 0; i < len; i++)
  {
    uint8_t b = msg[i];
    GPS_Serial.write(b);
    ckA += b;
    ckB += ckA;
  }
  GPS_Serial.write(ckA);
  GPS_Serial.write(ckB);
  GPS_Serial.flush();
}

bool overNmeaPrijem(unsigned long timeoutMs)
{
  unsigned long start = millis();
  int nalezeno = 0;
  while (millis() - start < timeoutMs)
  {
    while (GPS_Serial.available())
    {
      char c = GPS_Serial.read();
      if (c == '$' || c == 'G') nalezeno++;
      if (nalezeno >= 4) return true;
    }
    delay(5);
  }
  return false;
}

void nakonfigurujGpsUbx()
{
  GPS_Serial.setRxBufferSize(2048);
  GPS_Serial.begin(9600, SERIAL_8N1, RX_PIN, TX_PIN);
  delay(150);

  // 1. Přepnutí UART1 na 38400 baud (8N1, UBX+NMEA)
  const uint8_t ubxPrt38400[24] = {
    0x06, 0x00, 0x14, 0x00,
    0x01, 0x00, 0x00, 0x00,
    0xD0, 0x08, 0x00, 0x00,
    0x00, 0x96, 0x00, 0x00, // 38400 baud
    0x07, 0x00, 0x03, 0x00,
    0x00, 0x00, 0x00, 0x00
  };
  posliUbx(ubxPrt38400, sizeof(ubxPrt38400));
  delay(80);
  posliUbx(ubxPrt38400, sizeof(ubxPrt38400));
  delay(80);

  // Zkus přepnout ESP32 na 38400 a ověř, že modul opravdu posílá NMEA (řeší i klony)
  GPS_Serial.updateBaudRate(38400);
  delay(60);
  if (overNmeaPrijem(750))
  {
    gpsBaudAktivni = 38400;
  }
  else
  {
    GPS_Serial.updateBaudRate(9600);
    gpsBaudAktivni = 9600;
  }

  // 2. Ořezání zbytečných NMEA vět (nechá jen RMC + GGA)
  const uint8_t vypnout[] = { 0x01, 0x02, 0x03, 0x05 }; // GLL, GSA, GSV, VTG
  for (uint8_t id : vypnout)
  {
    uint8_t cfgMsg[7] = { 0x06, 0x01, 0x03, 0x00, 0xF0, id, 0x00 };
    posliUbx(cfgMsg, sizeof(cfgMsg));
    delay(25);
  }
  uint8_t cfgGga[7] = { 0x06, 0x01, 0x03, 0x00, 0xF0, 0x00, 0x01 };
  uint8_t cfgRmc[7] = { 0x06, 0x01, 0x03, 0x00, 0xF0, 0x04, 0x01 };
  posliUbx(cfgGga, sizeof(cfgGga)); delay(25);
  posliUbx(cfgRmc, sizeof(cfgRmc)); delay(25);

  // 3. Nastavení obnovovací frekvence na 5 Hz (perioda 200 ms)
  const uint8_t ubxRate5Hz[10] = {
    0x06, 0x08, 0x06, 0x00,
    0xC8, 0x00, // 200 ms
    0x01, 0x00, // navRate = 1
    0x01, 0x00  // GPS time
  };
  posliUbx(ubxRate5Hz, sizeof(ubxRate5Hz));
  delay(40);

  // 4. Dynamický model Automotive (rychlejší odezva na rozjezd a brzdění)
  uint8_t ubxNav5Auto[40] = { 0 };
  ubxNav5Auto[0] = 0x06; ubxNav5Auto[1] = 0x24;
  ubxNav5Auto[2] = 0x24; ubxNav5Auto[3] = 0x00;
  ubxNav5Auto[4] = 0x01; ubxNav5Auto[5] = 0x00; // mask: dynModel
  ubxNav5Auto[6] = 0x04;                        // 4 = Automotive
  posliUbx(ubxNav5Auto, sizeof(ubxNav5Auto));
  delay(40);

  Serial.printf("[GPS] Aktivni linka: %lu baud (UBX 5Hz + Automotive odeslano)\n",
                (unsigned long)gpsBaudAktivni);
}

// ==========================================
// 9. AKCELEROMETR + 50HZ FÚZE GPS & IMU
// ==========================================
void ctiSuroveOsyAuta(float &bok, float &dopredu, float &nahoru)
{
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  float rawX = a.acceleration.x / 9.81f;
  float rawY = a.acceleration.y / 9.81f;
  float rawZ = a.acceleration.z / 9.81f;

  // Svislá montáž GY-521 (INT nahoře):
  //   senzor X -> dopředu/dozadu auta
  //   senzor Y -> nahoru/dolů (svislá osa Z auta)
  //   senzor Z -> do boku (příčná osa X auta)
  bok     = rawZ * IMU_ZNAK_BOK;
  dopredu = rawX * IMU_ZNAK_DOPREDU;
  nahoru  = rawY * IMU_ZNAK_NAHORU;
}

void vynulujPeak()
{
  peakGX = peakGY = peakGTotal = 0.0f;
}

void kalibrujAkcelerometr()
{
  if (!mpuPripojeno) return;

  display.clearDisplay();
  display.setTextWrap(true);
  display.setTextColor(WHITE);
  display.setTextSize(1);
  display.setCursor(0, 20);
  display.println("Kalibrace G-senzoru");
  display.println("Nehybej se zarizenim...");
  display.display();

  const int n = 50;
  float sx = 0, sy = 0, sz = 0;
  for (int i = 0; i < n; i++)
  {
    float bx, by, bz;
    ctiSuroveOsyAuta(bx, by, bz);
    sx += bx; sy += by; sz += bz;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  offsetX = sx / n; offsetY = sy / n; offsetZ = sz / n;
  filtGX = filtGY = filtGZ = gX = gY = gZ = gTotal = dynBiasY = 0.0f;
  vynulujPeak();
}

void ctiAkcelerometrAFuzi(float dtSec)
{
  if (mpuPripojeno)
  {
    float bx, by, bz;
    ctiSuroveOsyAuta(bx, by, bz);

    float rawX = bx - offsetX;
    float rawY = by - offsetY;
    float rawZ = bz - offsetZ;

    // 50Hz exponenciální filtr otřesů (ekvivalentní vyhlazení proti děrám na silnici)
    const float alpha = 0.14f;
    filtGX += alpha * (rawX - filtGX);
    filtGY += alpha * (rawY - filtGY);
    filtGZ += alpha * (rawZ - filtGZ);

    gX = filtGX;
    gY = filtGY;
    gZ = filtGZ;
    gTotal = sqrtf(gX * gX + gY * gY);

    if (fabsf(gX) > peakGX) peakGX = fabsf(gX);
    if (fabsf(gY) > peakGY) peakGY = fabsf(gY);
    if (gTotal > peakGTotal) peakGTotal = gTotal;
    if (beziMereni && gTotal > aktVysl.peakG) aktVysl.peakG = gTotal;

    if (nahravam)
    {
      if (gTotal > secPeakG) secPeakG = gTotal;
      if (fabsf(gX) > fabsf(secPeakGX)) secPeakGX = gX;
      if (fabsf(gY) > fabsf(secPeakGY)) secPeakGY = gY;
    }
  }

  // Senzorová fúze rychlosti (GPS + podélné přetížení gY)
  unsigned long ted = millis();
  bool gpsCerstve = gps.location.isValid() && (ted - posledniGpsFixMs < 2500);

  if (!gpsCerstve)
  {
    fuzovanaRychlost = 0.0f;
    aktualni_rychlost = 0.0f;
    return;
  }

#if POUZIT_FUZI_IMU
  if (mpuPripojeno)
  {
    float accY = gY - dynBiasY;
    // Pásmo necitlivosti proti drobnému šumu motoru na volnoběh
    if (fabsf(accY) < 0.03f) accY = 0.0f;

    // Predikce rychlosti v km/h (1 G = 9.81 m/s^2 = 35.316 km/h/s)
    fuzovanaRychlost += accY * 35.316f * dtSec;
    if (fuzovanaRychlost < 0.0f) fuzovanaRychlost = 0.0f;

    // Detekce zastavení (ZUPT): při nízké GPS rychlosti a malém G okamžitá nula + korekce sklonu
    if (gpsRychlost < 1.8f && fabsf(gY - dynBiasY) < 0.06f)
    {
      if (klidOdMs == 0) klidOdMs = ted;
      if (ted - klidOdMs >= 250)
      {
        fuzovanaRychlost = 0.0f;
        dynBiasY += 0.04f * (gY - dynBiasY); // postupné odfiltrování sklonu vozovky
      }
    }
    else
    {
      klidOdMs = 0;
    }
    aktualni_rychlost = fuzovanaRychlost;
    return;
  }
#endif
  aktualni_rychlost = gpsRychlost;
}

void korigujFuziZGps(float novaGpsKmh)
{
  unsigned long ted = millis();
  bool zpomaluje = (novaGpsKmh < minulaGpsRychlost - 0.5f);

  // Při ustálené jízdě lehce koriguj bias sklonu silnice
  if (mpuPripojeno && novaGpsKmh > 15.0f && fabsf(novaGpsKmh - minulaGpsRychlost) < 0.6f)
  {
    dynBiasY += 0.03f * (gY - dynBiasY);
  }

  if (novaGpsKmh < 1.2f)
  {
    fuzovanaRychlost = 0.0f;
  }
  else if (zpomaluje && fuzovanaRychlost < 1.0f && novaGpsKmh < 12.0f)
  {
    // IMU už dobrzdilo do nuly, GPS jen opožděně dobíhá -> nevracej falešnou rychlost
    fuzovanaRychlost = 0.0f;
  }
  else
  {
    float wGps = (gpsAktualniHz >= 3.0f) ? 0.50f : 0.60f;
    fuzovanaRychlost = fuzovanaRychlost * (1.0f - wGps) + novaGpsKmh * wGps;
  }

  gpsRychlost = novaGpsKmh;
  minulaGpsRychlost = novaGpsKmh;
  posledniGpsSpeedMs = ted;
}

// ==========================================
// 10. VÝSLEDKY, INTERPOLACE A FILMOVÉ TITULKY
// ==========================================
void vynulujVysledky(VysledkyJizdy &v)
{
  strncpy(v.rezim, NAZVY_REZIMU[aktualniRezim], sizeof(v.rezim));
  v.t0_100 = v.t60_100 = v.t80_120 = v.t100_200 = v.t0_200 = -1.0f;
  v.t1_8 = v.trap1_8 = v.t1_4 = v.trap1_4 = -1.0f;
  v.maxKmh = 0.0f; v.peakG = 0.0f;
}

bool maAsponJedenVysledek(const VysledkyJizdy &v)
{
  return (v.t0_100 > 0 || v.t60_100 > 0 || v.t80_120 > 0 ||
          v.t100_200 > 0 || v.t0_200 > 0 || v.t1_8 > 0 || v.t1_4 > 0);
}

void resetujMereni()
{
  beziMereni = false; maPevnyStart = false;
  tStart0 = t60 = t80 = t100 = -1.0f;
  ujetaVzdalenost = 0.0f;
  vynulujVysledky(aktVysl);
}

float interpolujCas(float t1, float v1, float t2, float v2, float cil)
{
  float dv = v2 - v1;
  if (dv <= 0.01f) return t2;
  return t1 + ((cil - v1) / dv) * (t2 - t1);
}

void formatujRadekCas(char *cil, size_t vel, const char *popis, float cas)
{
  if (cas > 0.0f) snprintf(cil, vel, "%-8s %6.2f s", popis, cas);
  else            snprintf(cil, vel, "%-8s     --", popis);
}

void pripravTitulky(const VysledkyJizdy &v)
{
  snprintf(radkyTitulku[0], 24, "=== VYSLEDKY ===");
  formatujRadekCas(radkyTitulku[1], 24, "0-100:",   v.t0_100);
  formatujRadekCas(radkyTitulku[2], 24, "60-100:",  v.t60_100);
  formatujRadekCas(radkyTitulku[3], 24, "80-120:",  v.t80_120);
  formatujRadekCas(radkyTitulku[4], 24, "100-200:", v.t100_200);
  formatujRadekCas(radkyTitulku[5], 24, "0-200:",   v.t0_200);
  if (v.t1_8 > 0.0f) snprintf(radkyTitulku[6], 24, "1/8 mi: %5.2fs (%3.0f)", v.t1_8, v.trap1_8);
  else               snprintf(radkyTitulku[6], 24, "1/8 mi:      --");
  if (v.t1_4 > 0.0f) snprintf(radkyTitulku[7], 24, "1/4 mi: %5.2fs (%3.0f)", v.t1_4, v.trap1_4);
  else               snprintf(radkyTitulku[7], 24, "1/4 mi:      --");
  snprintf(radkyTitulku[8],  24, "Max:   %5.1f km/h", v.maxKmh);
  snprintf(radkyTitulku[9],  24, "Peak G: %4.2f G",   v.peakG);
  snprintf(radkyTitulku[10], 24, "[ENTER = zpet]");
  titulkyY = SCREEN_HEIGHT;
  obrazovka = OBR_TITULKY;
}

void ulozVysledkyNaSD(const VysledkyJizdy &v)
{
  if (!sdPripojeno || !sdMutex) return;
  if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(1000)) != pdTRUE) return;

  bool novySoubor = !SD.exists("/vysledky.csv");
  File f = SD.open("/vysledky.csv", FILE_APPEND);
  if (f)
  {
    if (novySoubor)
      f.println("cas_ms;rezim;t_0_100;t_60_100;t_80_120;t_100_200;t_0_200;t_1_8;trap_1_8;t_1_4;trap_1_4;max_kmh;peak_g");

    auto fmtCislo = [](float x, int des) -> String { String s(x, des); s.replace('.', ','); return s; };
    auto csvOpt   = [&](float x) -> String { return (x > 0.0f) ? fmtCislo(x, 2) : "--"; };

    f.printf("%lu;%s;%s;%s;%s;%s;%s;%s;%s;%s;%s;%s;%s\n",
             millis(), v.rezim,
             csvOpt(v.t0_100).c_str(), csvOpt(v.t60_100).c_str(),
             csvOpt(v.t80_120).c_str(), csvOpt(v.t100_200).c_str(),
             csvOpt(v.t0_200).c_str(), csvOpt(v.t1_8).c_str(),
             csvOpt(v.trap1_8).c_str(), csvOpt(v.t1_4).c_str(),
             csvOpt(v.trap1_4).c_str(),
             fmtCislo(v.maxKmh, 1).c_str(), fmtCislo(v.peakG, 2).c_str());
    f.close();
  }
  xSemaphoreGive(sdMutex);
}

void dokonciMereni()
{
  beziMereni = false; maPevnyStart = false;
  posledniVysl = aktVysl; maPosledniVysl = true;
  ulozVysledkyNaSD(posledniVysl);
  pripravTitulky(posledniVysl);
}

void zpracujKrokJizdy(float v, bool novaPoloha, double lat, double lon)
{
  float tNow = millis() / 1000.0f;

  if (obrazovka == OBR_TITULKY || !maPrevVzorek)
  {
    prevCasS = tNow; prevRychlost = v; maPrevVzorek = true;
    if (novaPoloha) { prevLat = lat; prevLon = lon; maPrevPolohu = true; }
    return;
  }

  if (!beziMereni && aktualniRezim != REZIM_PRUZNE && prevRychlost < 2.0f && v >= 2.0f)
  {
    resetujMereni();
    beziMereni = true; maPevnyStart = true;
    tStart0 = (prevRychlost < 1.0f) ? interpolujCas(prevCasS, prevRychlost, tNow, v, 1.0f) : prevCasS;
    aktVysl.maxKmh = v; aktVysl.peakG = gTotal;
  }

  if (prevRychlost < 60.0f && v >= 60.0f)
  {
    t60 = interpolujCas(prevCasS, prevRychlost, tNow, v, 60.0f);
    if (!beziMereni && aktualniRezim == REZIM_PRUZNE) { resetujMereni(); beziMereni = true; t60 = interpolujCas(prevCasS, prevRychlost, tNow, v, 60.0f); }
  }
  if (prevRychlost < 80.0f && v >= 80.0f)
  {
    t80 = interpolujCas(prevCasS, prevRychlost, tNow, v, 80.0f);
    if (!beziMereni && aktualniRezim == REZIM_PRUZNE) { resetujMereni(); beziMereni = true; t80 = interpolujCas(prevCasS, prevRychlost, tNow, v, 80.0f); }
  }
  if (prevRychlost < 100.0f && v >= 100.0f)
  {
    t100 = interpolujCas(prevCasS, prevRychlost, tNow, v, 100.0f);
    if (maPevnyStart && aktVysl.t0_100 < 0.0f) aktVysl.t0_100 = t100 - tStart0;
    if (t60 >= 0.0f && aktVysl.t60_100 < 0.0f) aktVysl.t60_100 = t100 - t60;
    if (!beziMereni && aktualniRezim == REZIM_PRUZNE) { resetujMereni(); beziMereni = true; t100 = interpolujCas(prevCasS, prevRychlost, tNow, v, 100.0f); }
  }
  if (prevRychlost < 120.0f && v >= 120.0f)
  {
    float t120 = interpolujCas(prevCasS, prevRychlost, tNow, v, 120.0f);
    if (t80 >= 0.0f && aktVysl.t80_120 < 0.0f) aktVysl.t80_120 = t120 - t80;
  }
  if (prevRychlost < 200.0f && v >= 200.0f)
  {
    float t200 = interpolujCas(prevCasS, prevRychlost, tNow, v, 200.0f);
    if (maPevnyStart && aktVysl.t0_200 < 0.0f) aktVysl.t0_200 = t200 - tStart0;
    if (t100 >= 0.0f && aktVysl.t100_200 < 0.0f) aktVysl.t100_200 = t200 - t100;
  }

  if (maPevnyStart && novaPoloha && maPrevPolohu)
  {
    float krokM = (float)TinyGPSPlus::distanceBetween(prevLat, prevLon, lat, lon);
    if (krokM > 0.0f && krokM < 120.0f)
    {
      float novaVzd = ujetaVzdalenost + krokM;
      if (ujetaVzdalenost < 201.17f && novaVzd >= 201.17f && aktVysl.t1_8 < 0.0f)
      {
        float frac = (201.17f - ujetaVzdalenost) / krokM;
        aktVysl.t1_8 = (prevCasS + frac * (tNow - prevCasS)) - tStart0;
        aktVysl.trap1_8 = prevRychlost + frac * (v - prevRychlost);
      }
      if (ujetaVzdalenost < 402.34f && novaVzd >= 402.34f && aktVysl.t1_4 < 0.0f)
      {
        float frac = (402.34f - ujetaVzdalenost) / krokM;
        aktVysl.t1_4 = (prevCasS + frac * (tNow - prevCasS)) - tStart0;
        aktVysl.trap1_4 = prevRychlost + frac * (v - prevRychlost);
      }
      ujetaVzdalenost = novaVzd;
    }
  }

  if (beziMereni)
  {
    if (v > aktVysl.maxKmh) aktVysl.maxKmh = v;
    bool splnenCil =
      (aktualniRezim == REZIM_0_100 && aktVysl.t0_100 > 0.0f) ||
      (aktualniRezim == REZIM_0_200 && aktVysl.t0_200 > 0.0f) ||
      (aktualniRezim == REZIM_1_8   && aktVysl.t1_8 > 0.0f)   ||
      (aktualniRezim == REZIM_1_4   && aktVysl.t1_4 > 0.0f);
    bool zpomalilPoVysledku = maAsponJedenVysledek(aktVysl) && (v < aktVysl.maxKmh - 15.0f);

    if (splnenCil || zpomalilPoVysledku) dokonciMereni();
    else if (maPevnyStart && v < 1.0f && (tNow - tStart0 > 2.5f)) resetujMereni();
  }

  prevCasS = tNow; prevRychlost = v;
  if (novaPoloha) { prevLat = lat; prevLon = lon; maPrevPolohu = true; }
}

// ==========================================
// 11. SD KARTA – BEZPEČNÝ NEBLOKUJÍCÍ ZÁZNAM TRASY
// ==========================================
bool platnyCsvNazev(const String &nazev)
{
  return nazev.startsWith("/") && nazev.endsWith(".csv") && nazev.indexOf("..") == -1;
}

String najdiDalsiNazevJizdy()
{
  char buf[24];
  for (int i = 1; i <= 999; i++)
  {
    snprintf(buf, sizeof(buf), "/jizda_%03d.csv", i);
    if (!SD.exists(buf)) return String(buf);
  }
  return "/jizda_999.csv";
}

bool spustZaznam()
{
  if (!sdPripojeno || nahravam || !sdMutex) return false;
  if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(1000)) != pdTRUE) return false;

  aktualniSoubor = najdiDalsiNazevJizdy();
  File f = SD.open(aktualniSoubor, FILE_WRITE);
  bool ok = false;
  if (f)
  {
    f.println("cas_ms,lat,lon,speed,peak_g,peak_gx,peak_gy,gz,alt");
    f.close();
    ok = true;
  }
  xSemaphoreGive(sdMutex);
  if (!ok) return false;

  logBufHead = logBufTail = 0;
  casStartuZaznamu = millis();
  posledniLog = 0;
  pocetBoduZaznamu = 0;
  secPeakG = secPeakGX = secPeakGY = 0.0f;
  nahravam = true;
  return true;
}

void vypradzniLogBufferNaSD(bool blokovat)
{
  if (logBufHead == logBufTail || !sdPripojeno || !sdMutex) return;
  TickType_t waitTicks = blokovat ? pdMS_TO_TICKS(1000) : 0;
  if (xSemaphoreTake(sdMutex, waitTicks) != pdTRUE) return;

  File f = SD.open(aktualniSoubor, FILE_APPEND);
  if (f)
  {
    while (logBufTail != logBufHead)
    {
      const LogBod &b = logBuf[logBufTail];
      String altStr = (b.altOk && isfinite(b.alt)) ? String(b.alt, 1) : "";
      f.printf("%lu,%.6f,%.6f,%.1f,%.2f,%.2f,%.2f,%.2f,%s\n",
               b.casMs, b.lat, b.lon, b.speed, b.peakG, b.peakGx, b.peakGy, b.gz, altStr.c_str());
      logBufTail = (logBufTail + 1) % LOG_BUF_CAP;
      pocetBoduZaznamu++;
    }
    f.close();
  }
  xSemaphoreGive(sdMutex);
}

void zastavZaznam()
{
  if (!nahravam) return;
  nahravam = false;
  vypradzniLogBufferNaSD(true);
  zneplatniCache(aktualniSoubor);
}

void pridejBodDoLogBufferu()
{
  if (!nahravam || !sdPripojeno || !gps.location.isValid()) return;
  int nextHead = (logBufHead + 1) % LOG_BUF_CAP;
  if (nextHead == logBufTail) return; // plný buffer

  LogBod &b = logBuf[logBufHead];
  b.casMs  = millis() - casStartuZaznamu;
  b.lat    = gps.location.lat();
  b.lon    = gps.location.lng();
  b.speed  = aktualni_rychlost;
  b.peakG  = secPeakG; b.peakGx = secPeakGX; b.peakGy = secPeakGY;
  b.gz     = gZ;
  b.altOk  = vyskaPlatna && gps.altitude.isValid();
  b.alt    = aktualni_vyska;
  logBufHead = nextHead;

  secPeakG = secPeakGX = secPeakGY = 0.0f;
}

// ==========================================
// 12. SDÍLENÝ SNÍMEK A ASYNCHRONNÍ REST API (CORE 0)
// ==========================================
void aktualizujSdilenySnimek()
{
  if (!stateMutex || xSemaphoreTake(stateMutex, 0) != pdTRUE) return;

  strncpy(sdilenySnimek.mode, NAZVY_REZIMU[aktualniRezim], sizeof(sdilenySnimek.mode));
  sdilenySnimek.speed      = aktualni_rychlost;
  sdilenySnimek.gpsSpeed   = gpsRychlost;
  sdilenySnimek.gpsHz      = gpsAktualniHz;
  sdilenySnimek.satellites = pocet_satelitu;
  sdilenySnimek.gpsFix     = gps.location.isValid() && (millis() - posledniGpsFixMs < 2500);
  sdilenySnimek.altOk      = vyskaPlatna && isfinite(aktualni_vyska);
  sdilenySnimek.alt        = sdilenySnimek.altOk ? aktualni_vyska : 0.0f;
  sdilenySnimek.gx = gX; sdilenySnimek.gy = gY; sdilenySnimek.gz = gZ;
  sdilenySnimek.gtotal = gTotal; sdilenySnimek.peakG = peakGTotal;
  sdilenySnimek.sdOk      = sdPripojeno;
  sdilenySnimek.recording = nahravam;
  sdilenySnimek.psramOk   = psramAktivni;
  sdilenySnimek.recPoints = pocetBoduZaznamu;
  strncpy(sdilenySnimek.recFile, aktualniSoubor.c_str(), sizeof(sdilenySnimek.recFile) - 1);

  const char *st = (obrazovka == OBR_TITULKY) ? "Hotovo! (Titulky)" : (beziMereni ? "Měřím..." : "Čekám");
  strncpy(sdilenySnimek.status, st, sizeof(sdilenySnimek.status) - 1);

  float cas = 0.0f;
  if (beziMereni && maPevnyStart && tStart0 >= 0.0f) cas = (millis() / 1000.0f) - tStart0;
  else if (maPosledniVysl && posledniVysl.t0_100 > 0) cas = posledniVysl.t0_100;
  sdilenySnimek.timeSec = cas;
  sdilenySnimek.vysl    = maPosledniVysl ? posledniVysl : aktVysl;

  xSemaphoreGive(stateMutex);
}

String sestavTelemetryJson()
{
  TelemSnapshot s;
  if (stateMutex && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE)
  {
    s = sdilenySnimek;
    xSemaphoreGive(stateMutex);
  }
  else return "{}";

  String staIp = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : "";
  String json;
  json.reserve(460);
  json += "{\"mode\":\"" + String(s.mode) + "\",";
  json += "\"speed\":" + String(s.speed, 1) + ",";
  json += "\"gps_speed\":" + String(s.gpsSpeed, 1) + ",";
  json += "\"gps_hz\":" + String(s.gpsHz, 1) + ",";
  json += "\"status\":\"" + String(s.status) + "\",";
  json += "\"time\":" + String(s.timeSec, 2) + ",";
  json += "\"satellites\":" + String(s.satellites) + ",";
  json += "\"gps_fix\":" + String(s.gpsFix ? "true" : "false") + ",";
  json += "\"alt_ok\":" + String(s.altOk ? "true" : "false") + ",";
  json += "\"alt\":" + String(s.alt, 1) + ",";
  json += "\"gx\":" + String(s.gx, 2) + ",\"gy\":" + String(s.gy, 2) + ",\"gz\":" + String(s.gz, 2) + ",";
  json += "\"gtotal\":" + String(s.gtotal, 2) + ",\"peak_g\":" + String(s.peakG, 2) + ",";
  json += "\"r0_100\":" + String(s.vysl.t0_100, 2) + ",\"r60_100\":" + String(s.vysl.t60_100, 2) + ",";
  json += "\"r80_120\":" + String(s.vysl.t80_120, 2) + ",\"r100_200\":" + String(s.vysl.t100_200, 2) + ",";
  json += "\"r0_200\":" + String(s.vysl.t0_200, 2) + ",\"r1_8\":" + String(s.vysl.t1_8, 2) + ",";
  json += "\"r1_4\":" + String(s.vysl.t1_4, 2) + ",\"rmax\":" + String(s.vysl.maxKmh, 1) + ",";
  json += "\"sd_ok\":" + String(s.sdOk ? "true" : "false") + ",";
  json += "\"recording\":" + String(s.recording ? "true" : "false") + ",";
  json += "\"rec_file\":\"" + String(s.recFile) + "\",\"rec_points\":" + String(s.recPoints) + ",";
  json += "\"sta_ip\":\"" + staIp + "\"}";
  return json;
}

void nastavWebServer()
{
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *req) {
  req->send(200, "text/html; charset=utf-8", HTML_ROOT);
});

server.on("/map", HTTP_GET, [](AsyncWebServerRequest *req) {
  req->send(200, "text/html; charset=utf-8", HTML_MAP);
});

  server.on("/api/telemetry", HTTP_GET, [](AsyncWebServerRequest *req) {
    AsyncWebServerResponse *resp = req->beginResponse(200, "application/json", sestavTelemetryJson());
    resp->addHeader("Access-Control-Allow-Origin", "*");
    req->send(resp);
  });

  server.on("/api/calibrate", HTTP_POST, [](AsyncWebServerRequest *req) {
    cmdCalibrate = true;
    req->send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/api/reset-peak", HTTP_POST, [](AsyncWebServerRequest *req) {
    cmdResetPeak = true;
    req->send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/api/record/toggle", HTTP_POST, [](AsyncWebServerRequest *req) {
    cmdToggleRec = true;
    req->send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/api/results", HTTP_GET, [](AsyncWebServerRequest *req) {
    if (!sdPripojeno) { req->send(404, "text/plain; charset=utf-8", "SD karta nepripojena."); return; }
    SharedBuf buf; size_t sz = 0;
    if (!nactiSouborDoPameti("/vysledky.csv", buf, sz, false))
    {
      req->send(404, "text/plain; charset=utf-8", "Zatim nejsou ulozeny zadne vysledky.");
      return;
    }
    AsyncWebServerResponse *resp = req->beginResponse("text/csv; charset=utf-8", sz,
      [buf, sz](uint8_t *out, size_t maxLen, size_t index) -> size_t {
        if (index >= sz) return 0;
        size_t n = min(maxLen, sz - index);
        memcpy(out, buf.get() + index, n);
        return n;
      });
    resp->addHeader("Access-Control-Allow-Origin", "*");
    if (req->hasParam("download"))
      resp->addHeader("Content-Disposition", "attachment; filename=\"vysledky.csv\"");
    req->send(resp);
  });

  server.on("/api/runs", HTTP_GET, [](AsyncWebServerRequest *req) {
    String json = "{\"apikey\":\"" + String(MAPY_API_KEY) + "\",\"files\":[";
    if (sdPripojeno && sdMutex && xSemaphoreTake(sdMutex, pdMS_TO_TICKS(1000)) == pdTRUE)
    {
      File root = SD.open("/");
      File f = root.openNextFile();
      bool prvni = true;
      while (f)
      {
        if (!f.isDirectory())
        {
          String nazev = String(f.name());
          if (!nazev.startsWith("/")) nazev = "/" + nazev;
          if (nazev.endsWith(".csv") && nazev != "/vysledky.csv")
          {
            if (!prvni) json += ",";
            json += "\"" + nazev + "\"";
            prvni = false;
          }
        }
        f.close();
        f = root.openNextFile();
      }
      root.close();
      xSemaphoreGive(sdMutex);
    }
    json += "]}";
    req->send(200, "application/json", json);
  });

  server.on("/api/run", HTTP_GET, [](AsyncWebServerRequest *req) {
    if (!sdPripojeno || !req->hasParam("file")) { req->send(400, "text/plain", "Chybi file"); return; }
    String nazev = req->getParam("file")->value();
    if (!platnyCsvNazev(nazev)) { req->send(404, "text/plain", "Neplatny nazev"); return; }
    if (nahravam && nazev == aktualniSoubor) { req->send(409, "text/plain", "Zastav zaznam"); return; }

    SharedBuf buf; size_t sz = 0;
    if (!nactiSouborDoPameti(nazev, buf, sz, true))
    {
      req->send(404, "text/plain", "Nenalezeno nebo prilis velke");
      return;
    }
    AsyncWebServerResponse *resp = req->beginResponse("text/csv", sz,
      [buf, sz](uint8_t *out, size_t maxLen, size_t index) -> size_t {
        if (index >= sz) return 0;
        size_t n = min(maxLen, sz - index);
        memcpy(out, buf.get() + index, n);
        return n;
      });
    if (req->hasParam("download"))
      resp->addHeader("Content-Disposition", "attachment; filename=\"" + nazev.substring(1) + "\"");
    req->send(resp);
  });

  server.on("/api/delete", HTTP_POST, [](AsyncWebServerRequest *req) {
    if (!sdPripojeno || !req->hasParam("file")) { req->send(400, "text/plain", "Chyba"); return; }
    String nazev = req->getParam("file")->value();
    if (platnyCsvNazev(nazev) && !(nahravam && nazev == aktualniSoubor) &&
        sdMutex && xSemaphoreTake(sdMutex, pdMS_TO_TICKS(1000)) == pdTRUE)
    {
      SD.remove(nazev);
      xSemaphoreGive(sdMutex);
      zneplatniCache(nazev);
    }
    req->send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/api/demo", HTTP_POST, [](AsyncWebServerRequest *req) {
    if (!sdPripojeno || !sdMutex || xSemaphoreTake(sdMutex, pdMS_TO_TICKS(1000)) != pdTRUE)
    {
      req->send(500, "text/plain", "SD err");
      return;
    }
    File f = SD.open("/demo_trasa.csv", FILE_WRITE);
    if (!f) { xSemaphoreGive(sdMutex); req->send(500, "text/plain", "Write err"); return; }
    f.println("cas_ms,lat,lon,speed,peak_g,peak_gx,peak_gy,gz,alt");
    f.println("1000,49.938000,17.901000,32.0,0.18,0.05,0.17,0.01,258.0");
    f.println("2000,49.938350,17.901450,54.5,0.42,0.08,0.41,0.02,263.5");
    f.println("3000,49.938720,17.901950,76.0,0.31,0.10,0.29,-0.01,271.2");
    f.println("4000,49.939050,17.902480,82.0,0.24,0.07,0.22,0.00,278.4");
    f.println("5000,49.939300,17.903000,68.0,0.78,0.14,-0.76,0.04,284.6");
    f.println("6000,49.939380,17.903580,52.0,0.89,0.86,-0.22,0.03,281.0");
    f.println("7000,49.939050,17.904100,58.0,0.52,0.48,0.12,0.01,272.5");
    f.println("8000,49.938750,17.904320,62.0,0.48,0.22,0.42,-0.02,266.8");
    f.println("9000,49.938250,17.902900,44.0,0.68,0.10,-0.66,0.02,261.2");
    f.println("10000,49.938000,17.901000,18.5,0.21,0.05,-0.20,0.01,257.6");
    f.close();
    xSemaphoreGive(sdMutex);
    zneplatniCache("/demo_trasa.csv");
    req->send(200, "application/json", "{\"ok\":true}");
  });

  server.addHandler(&events);
  server.begin();
}

// ==========================================
// 13. VYKRESLOVÁNÍ OLED, TLAČÍTKA A SERIAL TEST
// ==========================================
void vykresliTitulky()
{
  display.clearDisplay();
  display.setTextWrap(false);
  display.setTextColor(WHITE);
  display.setTextSize(1);
  const int vyskaRadku = 12;
  for (int i = 0; i < POCET_RADKU_TITULKU; i++)
  {
    int y = titulkyY + i * vyskaRadku;
    if (y > -vyskaRadku && y < SCREEN_HEIGHT) { display.setCursor(0, y); display.print(radkyTitulku[i]); }
  }
  if (nahravam)
  {
    display.fillRect(102, 0, 26, 10, WHITE);
    display.setTextColor(BLACK); display.setCursor(105, 1); display.print("REC");
  }
  display.display();
  titulkyY--;
  if (titulkyY < -(POCET_RADKU_TITULKU * vyskaRadku)) titulkyY = SCREEN_HEIGHT;
}

void aktualizujOled()
{
  display.clearDisplay();
  display.setTextWrap(false);
  display.setTextColor(WHITE);

  if (obrazovka == OBR_INFO)
  {
    display.setTextSize(1);
    display.setCursor(0, 0);  display.printf("Sat:%d %.0fHz SD:%s", pocet_satelitu, gpsAktualniHz, sdPripojeno ? "OK" : "ERR");
    display.setCursor(0, 14); display.printf("X:%.2f Y:%.2f Z:%.2f", gX, gY, gZ);
    display.setCursor(0, 26);
    if (vyskaPlatna && isfinite(aktualni_vyska))
      display.printf("Pk:%.2fG Alt:%dm", peakGTotal, (int)roundf(aktualni_vyska));
    else
      display.printf("Peak G: %.2f G", peakGTotal);
    display.setCursor(0, 40); display.print("IP: ");
    display.print(WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : "192.168.4.1");
    display.setCursor(0, 54); display.printf("PSRAM:%s SPI:%uM", psramAktivni ? "OK" : "NO", (unsigned)(aktivniSpiHz / 1000000));
    display.display();
    return;
  }

  display.setTextSize(3); display.setCursor(0, 0); display.print((int)aktualni_rychlost);
  display.setTextSize(1); display.print(" km/h");

  if (nahravam)
  {
    display.fillRect(102, 0, 26, 11, WHITE);
    display.setTextColor(BLACK); display.setCursor(105, 2); display.print("REC");
    display.setTextColor(WHITE);
  }
  else if (!sdPripojeno) { display.setCursor(106, 2); display.print("SD!"); }

  display.setTextSize(1); display.setCursor(0, 26);
  display.printf("[%s] G:%.2f", NAZVY_REZIMU[aktualniRezim], gTotal);

  display.setCursor(0, 38); display.setTextSize(2);
  if (beziMereni && maPevnyStart && tStart0 >= 0.0f) { display.print((millis() / 1000.0f) - tStart0, 2); display.print(" s"); }
  else if (beziMereni) display.print("MERIM..");
  else display.print("0.00 s");

  display.setTextSize(1); display.setCursor(0, 56);
  display.printf("Sat:%d | %s", pocet_satelitu, beziMereni ? "Jedu" : "Pripraven");
  display.display();
}

void obsluzTlacitka()
{
  uint8_t akceEnter = zkontrolujTlacitko(btnEnter);
  uint8_t akceMode  = zkontrolujTlacitko(btnMode);
  uint8_t akceRec   = zkontrolujTlacitko(btnRec);

  if (akceEnter == 1)
  {
    if (obrazovka == OBR_TITULKY) { obrazovka = OBR_JIZDA; resetujMereni(); }
    else if (beziMereni && maAsponJedenVysledek(aktVysl)) dokonciMereni();
    else if (maPosledniVysl) pripravTitulky(posledniVysl);
    else { resetujMereni(); vynulujPeak(); }
  }
  else if (akceEnter == 2) kalibrujAkcelerometr();

  if (akceMode == 1)
  {
    if (obrazovka == OBR_TITULKY) obrazovka = OBR_JIZDA;
    aktualniRezim = (RezimMereni)((aktualniRezim + 1) % 5);
    resetujMereni();
  }
  else if (akceMode == 2) obrazovka = (obrazovka == OBR_INFO) ? OBR_JIZDA : OBR_INFO;

  if (akceRec == 1) { if (nahravam) zastavZaznam(); else spustZaznam(); }
}

void zkontrolujSerialTest()
{
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd == "test")
  {
    strncpy(aktVysl.rezim, "TEST", sizeof(aktVysl.rezim));
    aktVysl.t0_100 = 7.42f; aktVysl.t60_100 = 3.18f; aktVysl.t80_120 = 4.12f;
    aktVysl.t100_200 = 16.85f; aktVysl.t0_200 = 24.27f; aktVysl.t1_8 = 9.82f;
    aktVysl.trap1_8 = 118.0f; aktVysl.t1_4 = 15.14f; aktVysl.trap1_4 = 148.0f;
    aktVysl.maxKmh = 203.4f; aktVysl.peakG = 0.74f;
    dokonciMereni();
    Serial.println("Spusteny testovaci titulky a zapsano do /vysledky.csv");
  }
}

// ==========================================
// 14. FREERTOS ÚLOHY (CORE 1 = SENZORY, CORE 0 = SSE)
// ==========================================
void sensorTask(void *pvParameters)
{
  unsigned long posledniMpu = millis();
  unsigned long posledniSprint = millis();
  unsigned long posledniOled = millis();
  unsigned long posledniSerial = millis();
  gpsHzOknoMs = millis();

  for (;;)
  {
    unsigned long ted = millis();

    // Zpracování asynchronních příkazů z webu (bezpečně na I2C/SPI vláknu)
    if (cmdCalibrate) { cmdCalibrate = false; kalibrujAkcelerometr(); }
    if (cmdResetPeak) { cmdResetPeak = false; vynulujPeak(); }
    if (cmdToggleRec) { cmdToggleRec = false; if (nahravam) zastavZaznam(); else spustZaznam(); }

    obsluzTlacitka();
    zkontrolujSerialTest();

    // Plynulé vyčítání 2KB UART bufferu GPS
    bool novaPoloha = false;
    while (GPS_Serial.available() > 0)
    {
      if (gps.encode(GPS_Serial.read()))
      {
        if (gps.satellites.isUpdated()) pocet_satelitu = gps.satellites.value();
        if (gps.altitude.isUpdated())
        {
          if (gps.altitude.isValid()) { aktualni_vyska = gps.altitude.meters(); vyskaPlatna = true; }
          else vyskaPlatna = false;
        }
        if (gps.location.isUpdated() && gps.location.isValid())
        {
          posledniGpsFixMs = ted;
          novaPoloha = true;
        }
        if (gps.speed.isUpdated())
        {
          gpsTickPocitadlo++;
          if (gps.location.isValid()) posledniGpsFixMs = ted;
          korigujFuziZGps(gps.speed.kmph());
        }
      }
    }

    // Měření reálné obnovovací frekvence GPS v Hz
    if (ted - gpsHzOknoMs >= 1000)
    {
      float dtOkno = (ted - gpsHzOknoMs) / 1000.0f;
      gpsAktualniHz = gpsTickPocitadlo / dtOkno;
      gpsTickPocitadlo = 0;
      gpsHzOknoMs = ted;
    }

    // 50 Hz čtení akcelerometru a fúze rychlosti
    if (ted - posledniMpu >= INTERVAL_MPU_MS)
    {
      float dtSec = (ted - posledniMpu) / 1000.0f;
      posledniMpu = ted;
      ctiAkcelerometrAFuzi(dtSec);
      aktualizujSdilenySnimek();
    }

    // 25 Hz vyhodnocení sprintů a průjezdních bran (nebo okamžitě při nové poloze)
    if (novaPoloha || (ted - posledniSprint >= INTERVAL_SPRINT_MS))
    {
      posledniSprint = ted;
      bool fixOk = gps.location.isValid() && (ted - posledniGpsFixMs < 2500);
      if (fixOk)
        zpracujKrokJizdy(aktualni_rychlost, novaPoloha, gps.location.lat(), gps.location.lng());
    }

    // 1 Hz záznam do RAM bufferu + neblokující zápis na SD
    if (nahravam && (ted - posledniLog >= INTERVAL_LOG_MS))
    {
      posledniLog = ted;
      pridejBodDoLogBufferu();
    }
    vypradzniLogBufferNaSD(false);

    // OLED (18 FPS titulky / 5 Hz běžná obrazovka)
    if (obrazovka == OBR_TITULKY)
    {
      if (ted - posledniScrollMs >= INTERVAL_SCROLL_MS) { posledniScrollMs = ted; vykresliTitulky(); }
    }
    else if (ted - posledniOled >= INTERVAL_OLED_MS)
    {
      posledniOled = ted;
      aktualizujOled();
    }

    // Diagnostika do Serial Monitoru (1x za sekundu)
    if (ted - posledniSerial >= INTERVAL_SERIAL_MS)
    {
      posledniSerial = ted;
      if (Serial && Serial.availableForWrite() >= 80)
      {
        Serial.printf("Rezim:%s | Sat:%d (%.1fHz @ %lu) | Fuz:%.1f GPS:%.1f km/h | G:%.2f | REC:%s\n",
                      NAZVY_REZIMU[aktualniRezim], pocet_satelitu, gpsAktualniHz,
                      (unsigned long)gpsBaudAktivni, aktualni_rychlost, gpsRychlost,
                      gTotal, nahravam ? "ON" : "OFF");
      }
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void webPushTask(void *pvParameters)
{
  for (;;)
  {
    if (events.count() > 0)
    {
      String payload = sestavTelemetryJson();
      events.send(payload.c_str(), "telemetry", millis());
    }
    vTaskDelay(pdMS_TO_TICKS(INTERVAL_SSE_MS));
  }
}

// ==========================================
// 15. SETUP & LOOP
// ==========================================
void setup()
{
  Serial.begin(115200);
  delay(200);

  stateMutex = xSemaphoreCreateMutex();
  sdMutex    = xSemaphoreCreateMutex();
  cacheMutex = xSemaphoreCreateMutex();
  psramAktivni = psramFound();

  pinMode(BTN_ENTER_PIN, INPUT);
  pinMode(BTN_MODE_PIN,  INPUT);
  pinMode(BTN_REC_PIN,   INPUT);

  Wire.begin(8, 9);
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
  display.display();

  if (mpu.begin(0x68, &Wire))
  {
    mpuPripojeno = true;
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setFilterBandwidth(MPU6050_BAND_10_HZ);
  }
  Wire.setClock(400000);
  if (mpuPripojeno) kalibrujAkcelerometr();

  // Inicializace MicroSD s automatickým snížením frekvence při rušení na kabelech
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  const uint32_t spiRychlosti[] = { 16000000, 8000000, 4000000 };
  for (uint32_t hz : spiRychlosti)
  {
    if (SD.begin(SD_CS, SPI, hz))
    {
      sdPripojeno = true;
      aktivniSpiHz = hz;
      break;
    }
    SD.end();
  }
  Serial.printf("[SYS] PSRAM: %s (%u KB) | SD: %s (%u MHz)\n",
                psramAktivni ? "OK" : "OFF",
                (unsigned)(ESP.getFreePsram() / 1024),
                sdPripojeno ? "OK" : "ERR",
                (unsigned)(aktivniSpiHz / 1000000));

  nakonfigurujGpsUbx();

  if (strlen(STA_SSID) > 0) { WiFi.mode(WIFI_AP_STA); WiFi.begin(STA_SSID, STA_PASS); }
  else                      { WiFi.mode(WIFI_AP); }
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.softAP(AP_SSID, AP_PASS);

  resetujMereni();
  aktualizujSdilenySnimek();
  nastavWebServer();

  // Rozdělení na dvě jádra ESP32-S3
  xTaskCreatePinnedToCore(sensorTask,  "SensorTask",  8192, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(webPushTask, "WebPushTask", 4096, nullptr, 1, nullptr, 0);
}

void loop()
{
  vTaskDelay(pdMS_TO_TICKS(1000));
}