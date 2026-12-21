#include <Arduino.h>
#include <TinyGPS++.h>
#include <HardwareSerial.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>
#include "secrets.h"

// ==========================================
// 1. KONFIGURACE WI-FI A MAPY.COM API
// ==========================================
const char *AP_SSID = SECRET_AP_SSID;
const char *AP_PASS = SECRET_AP_PASS;

const char *STA_SSID = SECRET_STA_SSID;
const char *STA_PASS = SECRET_STA_PASS;

const char *MAPY_API_KEY = SECRET_MAPY_API_KEY;

WebServer server(80);

// ==========================================
// 2. HARDWAROVÉ PINY
// ==========================================
// GPS (UART2)
TinyGPSPlus gps;
HardwareSerial GPS_Serial(2);
const int RX_PIN = 18;
const int TX_PIN = 17;

// MicroSD (SPI)
#define SD_CS   10
#define SD_MOSI 11
#define SD_SCK  12
#define SD_MISO 13

// 3 fyzická tlačítka (externí pull-down rezistory, napájení 3V3, GPIO jako INPUT)
#define BTN_ENTER_PIN 4  // Levé: Enter / Reset / dlouhý = kalibrace G
#define BTN_MODE_PIN  5  // Prostřední: Režim / dlouhý = Info displej
#define BTN_REC_PIN   6  // Pravé: Start / Stop záznamu na SD

// OLED (I2C piny 8, 9)
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// Logika tlačítek (externí pull-down)
#define BTN_STISK HIGH
#define BTN_KLID  LOW

// ==========================================
// 3. AKCELEROMETR + FILTR OTŘESŮ
// ==========================================
Adafruit_MPU6050 mpu;
bool mpuPripojeno = false;
float offsetX = 0.0f, offsetY = 0.0f, offsetZ = 0.0f;
float filtGX = 0.0f, filtGY = 0.0f, filtGZ = 0.0f;
float gX = 0.0f, gY = 0.0f, gZ = 0.0f, gTotal = 0.0f;
float peakGX = 0.0f, peakGY = 0.0f, peakGTotal = 0.0f;
float secPeakG = 0.0f, secPeakGX = 0.0f, secPeakGY = 0.0f;

// ==========================================
// 4. TELEMETRIE, REŽIMY A VÝSLEDKY (TITULKY)
// ==========================================
enum RezimMereni { REZIM_0_100, REZIM_0_200, REZIM_1_8, REZIM_1_4, REZIM_PRUZNE };
const char *NAZVY_REZIMU[] = { "0-100", "0-200", "1/8 mi", "1/4 mi", "Pruzne" };
RezimMereni aktualniRezim = REZIM_0_100;

enum OledObrazovka { OBR_JIZDA, OBR_INFO, OBR_TITULKY };
OledObrazovka obrazovka = OBR_JIZDA;

struct VysledkyJizdy {
  char rezim[10];
  float t0_100;
  float t60_100;
  float t80_120;
  float t100_200;
  float t0_200;
  float t1_8;
  float trap1_8;
  float t1_4;
  float trap1_4;
  float maxKmh;
  float peakG;
};

VysledkyJizdy aktVysl;
VysledkyJizdy posledniVysl;
bool maPosledniVysl = false;

bool beziMereni = false;
bool maPevnyStart = false;
float tStart0 = -1.0f, t60 = -1.0f, t80 = -1.0f, t100 = -1.0f;
float ujetaVzdalenost = 0.0f;
float aktualni_rychlost = 0.0f;
float aktualni_vyska = 0.0f;
bool vyskaPlatna = false;
int pocet_satelitu = 0;

// Pro lineární interpolaci 1Hz GPS
bool maPrevVzorek = false;
float prevCasS = 0.0f;
float prevRychlost = 0.0f;
bool maPrevPolohu = false;
double prevLat = 0.0, prevLon = 0.0;
unsigned long posledniGpsKrokMs = 0;

// Filmové titulky na OLED
const int POCET_RADKU_TITULKU = 11;
char radkyTitulku[POCET_RADKU_TITULKU][24];
int titulkyY = SCREEN_HEIGHT;
unsigned long posledniScrollMs = 0;

// SD karta a logování trasy
bool sdPripojeno = false;
bool nahravam = false;
File logFile;
String aktualniSoubor = "";
unsigned long casStartuZaznamu = 0;
unsigned long posledniLog = 0;
unsigned long pocetBoduZaznamu = 0;

// Časovače
unsigned long posledniMpu = 0;
unsigned long posledniOled = 0;
unsigned long posledniSerial = 0;

const unsigned long INTERVAL_MPU_MS    = 40;   // 25 Hz
const unsigned long INTERVAL_OLED_MS   = 200;  // 5 Hz (běžný režim)
const unsigned long INTERVAL_SCROLL_MS = 55;   // ~18 FPS (plynulé titulky)
const unsigned long INTERVAL_SERIAL_MS = 500;
const unsigned long INTERVAL_LOG_MS    = 1000;

// ==========================================
// 5. OBSLUHA TLAČÍTEK (DEBOUNCE + KRÁTKÝ/DLOUHÝ)
// ==========================================
struct Tlacitko {
  uint8_t pin;
  bool posledniCteni;
  bool stabilniStav;
  unsigned long casZmeny;
  unsigned long casStisku;
  bool dlouhyVyvolan;
};

Tlacitko btnEnter = { BTN_ENTER_PIN, BTN_KLID, BTN_KLID, 0, 0, false };
Tlacitko btnMode  = { BTN_MODE_PIN,  BTN_KLID, BTN_KLID, 0, 0, false };
Tlacitko btnRec   = { BTN_REC_PIN,   BTN_KLID, BTN_KLID, 0, 0, false };

// Vrací: 0 = nic, 1 = krátký stisk, 2 = dlouhý stisk (1,2 s)
uint8_t zkontrolujTlacitko(Tlacitko &b)
{
  bool cteni = digitalRead(b.pin);
  unsigned long ted = millis();

  if (cteni != b.posledniCteni)
  {
    b.casZmeny = ted;
    b.posledniCteni = cteni;
  }

  if ((ted - b.casZmeny) > 45)
  {
    if (cteni != b.stabilniStav)
    {
      b.stabilniStav = cteni;
      if (b.stabilniStav == BTN_STISK)
      {
        b.casStisku = ted;
        b.dlouhyVyvolan = false;
      }
      else
      {
        if (!b.dlouhyVyvolan) return 1; // Krátký stisk po puštění
      }
    }
    else if (b.stabilniStav == BTN_STISK && !b.dlouhyVyvolan && (ted - b.casStisku >= 1200))
    {
      b.dlouhyVyvolan = true;
      return 2; // Dlouhý stisk
    }
  }
  return 0;
}

// ==========================================
// 6. HTML ŠABLONY V PROGMEM
// ==========================================
const char HTML_ROOT[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="cs"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>RaceBox Telemetrie</title><style>
body{font-family:sans-serif;background:#0f1115;color:#fff;text-align:center;padding:14px;margin:0;}
.card{background:#1a1d24;border-radius:16px;padding:20px;max-width:360px;margin:auto;box-shadow:0 8px 24px rgba(0,0,0,.45);}
.speed{font-size:62px;color:#00e676;font-weight:bold;line-height:1.05;}
.time-val{font-size:28px;color:#29b6f6;font-weight:bold;}
.box{margin:12px 0;padding:12px;background:#13151b;border-radius:10px;font-size:13px;line-height:1.6;}
.gval{color:#ffb300;font-weight:bold;}
.zval{color:#8a909d;font-weight:bold;}
.pval{color:#ff5252;font-weight:bold;}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:6px;text-align:left;margin-top:8px;font-size:12px;}
.grid div{background:#1a1d24;padding:6px 8px;border-radius:6px;}
.grid b{color:#29b6f6;float:right;}
canvas{display:block;margin:8px auto 10px auto;background:#0f1115;border-radius:50%;}
.btns{display:flex;gap:8px;justify-content:center;margin-top:8px;}
button,a.btn{background:#262b35;color:#fff;border:1px solid #3a4150;border-radius:8px;padding:9px 11px;font-size:13px;cursor:pointer;flex:1;text-decoration:none;display:inline-block;box-sizing:border-box;font-weight:600;}
button:active,a.btn:active{background:#3a4150;}
.btn-rec{background:#b71c1c;border-color:#e53935;}
.btn-stop{background:#2e7d32;border-color:#43a047;}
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
      <div>0-100 <b id="r0100">--</b></div>
      <div>60-100 <b id="r60100">--</b></div>
      <div>80-120 <b id="r80120">--</b></div>
      <div>100-200 <b id="r100200">--</b></div>
      <div>0-200 <b id="r0200">--</b></div>
      <div>1/8 mi <b id="r18">--</b></div>
      <div>1/4 mi <b id="r14">--</b></div>
      <div>Max <b id="rmax">--</b></div>
    </div>
    <div class="btns">
      <button onclick="stahniVysledky()">Stáhnout vysledky.csv</button>
    </div>
  </div>

  <div class="box">
    <div id="sdStatus">SD karta: kontroluji...</div>
    <div class="btns">
      <button id="recBtn" class="btn-rec" onclick="prepniZaznam()">Start záznamu</button>
    </div>
    <a class="btn btn-map" href="/map">Otevřít mapu jízd (/map)</a>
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
    <div id="alt">Výška: -- m n. m.</div>
    <div id="staIp"></div>
  </div>
</div>
<script>
const canvas=document.getElementById('gmeter'),ctx=canvas.getContext('2d');
const cx=canvas.width/2,cy=canvas.height/2,maxG=1.5,maxR=76,stopa=[];
let pauzaPolling=false;
const fmt=v=>(v!==null&&v>=0)?v.toFixed(2)+'s':'--';
function nakresliGmeter(gx,gy){
  ctx.clearRect(0,0,canvas.width,canvas.height);
  [0.5,1.0,1.5].forEach(g=>{
    const r=(g/maxG)*maxR;
    ctx.beginPath();ctx.arc(cx,cy,r,0,Math.PI*2);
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
async function nactiData(){
  if(pauzaPolling){setTimeout(nactiData,200);return;}
  try{
    const d=await (await fetch('/api/telemetry')).json();
    document.getElementById('modeLbl').innerText=d.mode;
    document.getElementById('spd').innerText=d.speed.toFixed(1);
    document.getElementById('stat').innerText=d.status;
    document.getElementById('timer').innerText=d.time.toFixed(2)+' s';
    document.getElementById('sat').innerText='Satelity: '+d.satellites+(d.gps_fix?' (FIX OK)':' (čekám na signál)');
    document.getElementById('alt').innerText='Výška: '+(d.alt_ok?d.alt.toFixed(0)+' m n. m.':'-- m n. m.');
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
  }catch(e){}
  setTimeout(nactiData,120);
}
nakresliGmeter(0,0);nactiData();
function kalibruj(){fetch('/api/calibrate',{method:'POST'});}
function resetPeak(){fetch('/api/reset-peak',{method:'POST'});}
function prepniZaznam(){fetch('/api/record/toggle',{method:'POST'});}
async function stahniVysledky(){
  pauzaPolling=true;
  try{
    const r=await fetch('/api/results');
    if(!r.ok){alert(await r.text());return;}
    const url=URL.createObjectURL(await r.blob());
    const a=document.createElement('a');a.href=url;a.download='vysledky.csv';
    document.body.appendChild(a);a.click();a.remove();URL.revokeObjectURL(url);
  }catch(e){alert('Nepodarilo se stahnout vysledky.csv – zkontroluj pripojeni k ESP32.');}
  finally{pauzaPolling=false;}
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
.btn-primary{background:#1565c0;border-color:#1e88e5;}
.btn-city{background:#2e7d32;border-color:#43a047;}
.btn-danger{background:#8e1b1b;border-color:#c62828;}
.map-box{position:relative;height:58vh;min-height:340px;background:#13151b;border-radius:12px;overflow:hidden;border:1px solid #262b35;}
#leafletMap{width:100%;height:100%;}
#offlineCanvas{width:100%;height:100%;display:none;}
.banner{font-size:12px;color:#ffb300;background:#1a1d24;padding:8px 12px;border-radius:8px;margin-bottom:10px;display:none;}
.stats{display:grid;grid-template-columns:repeat(auto-fit,minmax(125px,1fr));gap:8px;margin-top:10px;}
.stat-card{background:#1a1d24;padding:10px;border-radius:10px;text-align:center;}
.stat-lbl{font-size:11px;color:#8a909d;text-transform:uppercase;}
.stat-val{font-size:18px;font-weight:bold;margin-top:3px;}
.legend{display:flex;flex-wrap:wrap;gap:14px;justify-content:center;font-size:12px;color:#ccc;margin-top:10px;}
.dot{display:inline-block;width:11px;height:11px;border-radius:50%;margin-right:5px;vertical-align:middle;}
.panel{background:#1a1d24;border-radius:12px;padding:12px;margin-top:10px;border:1px solid #262b35;}
.panel-title{font-size:12px;color:#8a909d;text-transform:uppercase;margin-bottom:8px;display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap;}
#altCanvas{width:100%;height:150px;display:block;background:#13151b;border-radius:8px;}
.city-row{margin:7px 0;font-size:13px;}
.city-head{display:flex;justify-content:space-between;margin-bottom:3px;gap:8px;}
.city-bar-bg{height:8px;background:#13151b;border-radius:4px;overflow:hidden;}
.city-bar{height:100%;border-radius:4px;}
.mapy-logo{position:absolute;left:10px;bottom:10px;z-index:1000;background:rgba(255,255,255,.88);padding:2px 6px;border-radius:4px;font-size:11px;font-weight:bold;color:#111;text-decoration:none;display:none;}
</style></head><body>
<div class="wrap">
  <div class="top">
    <a class="btn" href="/">← Telemetrie</a>
    <select id="runSelect"></select>
    <button class="btn-primary" onclick="nactiVybranouJizdu()">Zobrazit</button>
    <button class="btn-city" id="cityBtn" onclick="nactiHraniceObci()">Hranice obcí</button>
    <button onclick="stahniCsv()">CSV</button>
    <button onclick="vytvorDemo()">Demo trasa</button>
    <button onclick="prepniRezim()" id="modeBtn">Offline plátno</button>
    <button class="btn-danger" onclick="smazJizdu()">Smazat</button>
  </div>
  <div id="infoBanner" class="banner"></div>
  <div class="map-box">
    <div id="leafletMap"></div>
    <canvas id="offlineCanvas"></canvas>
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
    <div class="panel-title">
      <span>Výškový profil trasy</span>
      <span id="altNote" style="color:#ccc;text-transform:none;"></span>
    </div>
    <canvas id="altCanvas"></canvas>
  </div>
  <div class="panel" id="cityBox" style="display:none;">
    <div class="panel-title">
      <span>Projeté obce a města (podle ujeté vzdálenosti)</span>
      <span style="color:#8a909d;text-transform:none;">Zdroj: OpenStreetMap Overpass API</span>
    </div>
    <div id="cityList"></div>
  </div>
</div>
<script>
let mapyApiKey='',leafletMap=null,trackLayer=null,cityLayer=null,pouzitOffline=false,aktualniBody=[];
const BARVY_OBCI=['#42a5f5','#ab47bc','#26a69a','#ffa726','#ec407a','#7e57c2','#66bb6a','#29b6f6','#ff7043','#8d6e63'];
const escHtml=s=>String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;');
function barvaPodleG(g){return g>=0.65?'#ff5252':(g>=0.35?'#ffb300':'#00e676');}
function klasifikujManevr(p){
  if(p.g<0.35)return'Normální jízda';
  const ostry=p.g>=0.65;
  if(Math.abs(p.gx)>=Math.abs(p.gy))return ostry?'Ostrá zatáčka':'Svižná zatáčka';
  return p.gy<0?(ostry?'Prudké brzdění':'Silnější brzdění'):(ostry?'Prudké zrychlení':'Svižné zrychlení');
}
function zobrazBanner(text){
  const b=document.getElementById('infoBanner');
  b.style.display=text?'block':'none';b.innerText=text||'';
}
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
  zobrazBanner('');
  document.getElementById('offlineCanvas').style.display='none';
  document.getElementById('leafletMap').style.display='block';
  document.getElementById('mapyLogo').style.display='block';
  document.getElementById('modeBtn').innerText='Offline plátno';
  if(!leafletMap){
    leafletMap=L.map('leafletMap').setView([49.9387,17.9026],14);
    L.tileLayer('https://api.mapy.com/v1/maptiles/basic/256/{z}/{x}/{y}?apikey='+encodeURIComponent(mapyApiKey),{
      minZoom:0,maxZoom:19,attribution:'&copy; Seznam.cz a.s. a další'
    }).addTo(leafletMap);
    cityLayer=L.layerGroup().addTo(leafletMap);
    trackLayer=L.layerGroup().addTo(leafletMap);
  }
  setTimeout(()=>leafletMap.invalidateSize(),100);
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
    trackLayer.clearLayers();const bounds=[];
    for(let i=1;i<body.length;i++){
      const a=body[i-1],b=body[i];
      const altTxt=!isNaN(b.alt)?('<br>Výška: '+Math.round(b.alt)+' m n. m.'):'';
      L.polyline([[a.lat,a.lon],[b.lat,b.lon]],{color:barvaPodleG(b.g),weight:6,opacity:.92})
        .bindPopup('<b>'+klasifikujManevr(b)+'</b><br>Rychlost: '+b.speed.toFixed(1)+' km/h<br>Peak G: '+b.g.toFixed(2)+' G'+altTxt)
        .addTo(trackLayer);
      bounds.push([b.lat,b.lon]);
    }
    L.circleMarker([body[0].lat,body[0].lon],{radius:7,color:'#fff',fillColor:'#00e676',fillOpacity:1}).bindPopup('Start').addTo(trackLayer);
    const l=body[body.length-1];
    L.circleMarker([l.lat,l.lon],{radius:7,color:'#fff',fillColor:'#29b6f6',fillOpacity:1}).bindPopup('Cíl').addTo(trackLayer);
    leafletMap.fitBounds(bounds,{padding:[30,30]});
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
      body:'data='+encodeURIComponent(q)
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
        if(ob.outers.length===1&&ob.inners.length>0){
          L.polygon([ob.outers[0],...ob.inners],opts).bindTooltip(tip,{sticky:true}).addTo(cityLayer);
        }else{
          ob.outers.forEach(ring=>L.polygon(ring,opts).bindTooltip(tip,{sticky:true}).addTo(cityLayer));
        }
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
    document.getElementById('cityBox').style.display='block';
    zobrazBanner('');
  }catch(e){
    zobrazBanner('Nepodařilo se načíst hranice obcí (Overpass API je zaneprázdněné nebo chybí internet). Zkus to za chvilku znovu.');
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
async function nactiVybranouJizdu(){
  const f=document.getElementById('runSelect').value;if(!f)return;
  const r=await fetch('/api/run?file='+encodeURIComponent(f));
  if(r.ok)vykresliBody(parsujCsv(await r.text()));
}
function stahniCsv(){const f=document.getElementById('runSelect').value;if(f)window.location.href='/api/run?file='+encodeURIComponent(f)+'&download=1';}
async function vytvorDemo(){await fetch('/api/demo',{method:'POST'});await nactiSeznamJizd();document.getElementById('runSelect').value='/demo_trasa.csv';nactiVybranouJizdu();}
async function smazJizdu(){const f=document.getElementById('runSelect').value;if(f&&confirm('Smazat '+f+'?')){await fetch('/api/delete?file='+encodeURIComponent(f),{method:'POST'});nactiSeznamJizd();}}
function prepniRezim(){pouzitOffline=!pouzitOffline;vykresliBody(aktualniBody);}
nactiSeznamJizd();
</script></body></html>
)rawliteral";

// ==========================================
// 7. AKCELEROMETR (S PŘIPRAVENÝM MAPOVÁNÍM OS)
// ==========================================
void ctiSuroveOsyAuta(float &bok, float &dopredu, float &nahoru)
{
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // Vodorovné uložení (pro svislou montáž v krabičce stačí prohodit tady na jednom místě)
  bok     = a.acceleration.x / 9.81f;
  dopredu = a.acceleration.y / 9.81f;
  nahoru  = a.acceleration.z / 9.81f;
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
    delay(10);
  }
  offsetX = sx / n; offsetY = sy / n; offsetZ = sz / n;
  filtGX = filtGY = filtGZ = gX = gY = gZ = gTotal = 0.0f;
  vynulujPeak();
}

void ctiAkcelerometr()
{
  if (!mpuPripojeno) return;

  float bx, by, bz;
  ctiSuroveOsyAuta(bx, by, bz);

  float rawX = bx - offsetX;
  float rawY = by - offsetY;
  float rawZ = bz - offsetZ;

  // Exponenciální filtr otřesů (odstraní milisekundové rázy od děr na silnici)
  const float alpha = 0.22f;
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

// ==========================================
// 8. VÝSLEDKY, INTERPOLACE A FILMOVÉ TITULKY
// ==========================================
void vynulujVysledky(VysledkyJizdy &v)
{
  strncpy(v.rezim, NAZVY_REZIMU[aktualniRezim], sizeof(v.rezim));
  v.t0_100 = v.t60_100 = v.t80_120 = v.t100_200 = v.t0_200 = -1.0f;
  v.t1_8 = v.trap1_8 = v.t1_4 = v.trap1_4 = -1.0f;
  v.maxKmh = 0.0f;
  v.peakG = 0.0f;
}

bool maAsponJedenVysledek(const VysledkyJizdy &v)
{
  return (v.t0_100 > 0 || v.t60_100 > 0 || v.t80_120 > 0 ||
          v.t100_200 > 0 || v.t0_200 > 0 || v.t1_8 > 0 || v.t1_4 > 0);
}

void resetujMereni()
{
  beziMereni = false;
  maPevnyStart = false;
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
  if (!sdPripojeno) return;

  bool novySoubor = !SD.exists("/vysledky.csv");
  File f = SD.open("/vysledky.csv", FILE_APPEND);
  if (!f) return;

  if (novySoubor)
  {
    f.println("cas_ms;rezim;t_0_100;t_60_100;t_80_120;t_100_200;t_0_200;t_1_8;trap_1_8;t_1_4;trap_1_4;max_kmh;peak_g");
  }

  auto fmtCislo = [](float x, int des) -> String {
    String s(x, des);
    s.replace('.', ',');
    return s;
  };
  auto csvOpt = [&](float x) -> String {
    return (x > 0.0f) ? fmtCislo(x, 2) : "--";
  };

  f.printf("%lu;%s;%s;%s;%s;%s;%s;%s;%s;%s;%s;%s;%s\n",
           millis(), v.rezim,
           csvOpt(v.t0_100).c_str(), csvOpt(v.t60_100).c_str(),
           csvOpt(v.t80_120).c_str(), csvOpt(v.t100_200).c_str(),
           csvOpt(v.t0_200).c_str(), csvOpt(v.t1_8).c_str(),
           csvOpt(v.trap1_8).c_str(), csvOpt(v.t1_4).c_str(),
           csvOpt(v.trap1_4).c_str(),
           fmtCislo(v.maxKmh, 1).c_str(),
           fmtCislo(v.peakG, 2).c_str());
  f.close();
}

void dokonciMereni()
{
  beziMereni = false;
  maPevnyStart = false;
  posledniVysl = aktVysl;
  maPosledniVysl = true;

  ulozVysledkyNaSD(posledniVysl);
  pripravTitulky(posledniVysl);
}

void zpracujKrokJizdy(float v, bool platnaPoloha, double lat, double lon)
{
  aktualni_rychlost = v;
  float tNow = millis() / 1000.0f;

  // Dokud běží titulky, nespouštěj nové měření (čeká se na Enter)
  if (obrazovka == OBR_TITULKY)
  {
    prevCasS = tNow; prevRychlost = v; maPrevVzorek = true;
    if (platnaPoloha) { prevLat = lat; prevLon = lon; maPrevPolohu = true; }
    return;
  }

  if (!maPrevVzorek)
  {
    prevCasS = tNow; prevRychlost = v; maPrevVzorek = true;
    if (platnaPoloha) { prevLat = lat; prevLon = lon; maPrevPolohu = true; }
    return;
  }

  // 1. Start z místa (pro 0-100, 0-200, 1/8, 1/4 míle)
  if (!beziMereni && aktualniRezim != REZIM_PRUZNE && prevRychlost < 2.0f && v >= 2.0f)
  {
    resetujMereni();
    beziMereni = true;
    maPevnyStart = true;
    tStart0 = (prevRychlost < 1.0f) ? interpolujCas(prevCasS, prevRychlost, tNow, v, 1.0f) : prevCasS;
    aktVysl.maxKmh = v;
    aktVysl.peakG = gTotal;
  }

  // 2. Průjezdy rychlostními branami (interpolovaně, funguje i za jízdy)
  if (prevRychlost < 60.0f && v >= 60.0f)
  {
    t60 = interpolujCas(prevCasS, prevRychlost, tNow, v, 60.0f);
    if (!beziMereni && aktualniRezim == REZIM_PRUZNE)
    {
      resetujMereni(); beziMereni = true; t60 = interpolujCas(prevCasS, prevRychlost, tNow, v, 60.0f);
    }
  }

  if (prevRychlost < 80.0f && v >= 80.0f)
  {
    t80 = interpolujCas(prevCasS, prevRychlost, tNow, v, 80.0f);
    if (!beziMereni && aktualniRezim == REZIM_PRUZNE)
    {
      resetujMereni(); beziMereni = true; t80 = interpolujCas(prevCasS, prevRychlost, tNow, v, 80.0f);
    }
  }

  if (prevRychlost < 100.0f && v >= 100.0f)
  {
    t100 = interpolujCas(prevCasS, prevRychlost, tNow, v, 100.0f);
    if (maPevnyStart && aktVysl.t0_100 < 0.0f) aktVysl.t0_100 = t100 - tStart0;
    if (t60 >= 0.0f && aktVysl.t60_100 < 0.0f) aktVysl.t60_100 = t100 - t60;
    if (!beziMereni && aktualniRezim == REZIM_PRUZNE)
    {
      resetujMereni(); beziMereni = true; t100 = interpolujCas(prevCasS, prevRychlost, tNow, v, 100.0f);
    }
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

  // 3. Vzdálenost pro 1/8 a 1/4 míle při startu z místa
  if (maPevnyStart && platnaPoloha && maPrevPolohu)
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

  // 4. Vyhodnocení ukončení měření a spuštění titulků
  if (beziMereni)
  {
    if (v > aktVysl.maxKmh) aktVysl.maxKmh = v;

    bool splnenCil =
      (aktualniRezim == REZIM_0_100 && aktVysl.t0_100 > 0.0f) ||
      (aktualniRezim == REZIM_0_200 && aktVysl.t0_200 > 0.0f) ||
      (aktualniRezim == REZIM_1_8   && aktVysl.t1_8 > 0.0f)   ||
      (aktualniRezim == REZIM_1_4   && aktVysl.t1_4 > 0.0f);

    bool zpomalilPoVysledku = maAsponJedenVysledek(aktVysl) && (v < aktVysl.maxKmh - 15.0f);

    if (splnenCil || zpomalilPoVysledku)
    {
      dokonciMereni();
    }
    else if (maPevnyStart && v < 1.0f && (tNow - tStart0 > 2.5f))
    {
      resetujMereni();
    }
  }

  prevCasS = tNow;
  prevRychlost = v;
  if (platnaPoloha) { prevLat = lat; prevLon = lon; maPrevPolohu = true; }
}

// ==========================================
// 9. SD KARTA – ZÁZNAM TRASY DO CSV (VČETNĚ ALT)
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
  if (!sdPripojeno || nahravam) return false;
  aktualniSoubor = najdiDalsiNazevJizdy();
  logFile = SD.open(aktualniSoubor, FILE_WRITE);
  if (!logFile) return false;

  logFile.println("cas_ms,lat,lon,speed,peak_g,peak_gx,peak_gy,gz,alt");
  logFile.flush();
  nahravam = true;
  casStartuZaznamu = millis();
  posledniLog = 0;
  pocetBoduZaznamu = 0;
  secPeakG = secPeakGX = secPeakGY = 0.0f;
  return true;
}

void zastavZaznam()
{
  if (!nahravam) return;
  logFile.flush();
  logFile.close();
  nahravam = false;
}

void zapisBodNaSD()
{
  if (!nahravam || !sdPripojeno || !gps.location.isValid()) return;
  String altStr = (vyskaPlatna && gps.altitude.isValid() && isfinite(aktualni_vyska))
                    ? String(aktualni_vyska, 1)
                    : "";
  logFile.printf("%lu,%.6f,%.6f,%.1f,%.2f,%.2f,%.2f,%.2f,%s\n",
                 millis() - casStartuZaznamu, gps.location.lat(), gps.location.lng(),
                 aktualni_rychlost, secPeakG, secPeakGX, secPeakGY, gZ, altStr.c_str());
  logFile.flush();
  pocetBoduZaznamu++;
  secPeakG = secPeakGX = secPeakGY = 0.0f;
}

// ==========================================
// 10. WEBOVÉ HANDLERY A REST API
// ==========================================
void handleRoot() { server.sendHeader("Connection", "close"); server.send_P(200, "text/html", HTML_ROOT); }
void handleMap()  { server.sendHeader("Connection", "close"); server.send_P(200, "text/html", HTML_MAP); }

void handleTelemetryApi()
{
  String statusText = (obrazovka == OBR_TITULKY) ? "Hotovo! (Titulky)" : (beziMereni ? "Měřím..." : "Čekám");
  float beziciCas = 0.0f;
  if (beziMereni && maPevnyStart && tStart0 >= 0.0f) beziciCas = (millis() / 1000.0f) - tStart0;
  else if (maPosledniVysl && posledniVysl.t0_100 > 0) beziciCas = posledniVysl.t0_100;

  const VysledkyJizdy &v = maPosledniVysl ? posledniVysl : aktVysl;
  String staIp = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : "";
  bool altOk = vyskaPlatna && isfinite(aktualni_vyska);

  String json = "{";
  json += "\"mode\":\"" + String(NAZVY_REZIMU[aktualniRezim]) + "\",";
  json += "\"speed\":" + String(aktualni_rychlost, 1) + ",";
  json += "\"status\":\"" + statusText + "\",";
  json += "\"time\":" + String(beziciCas, 2) + ",";
  json += "\"satellites\":" + String(pocet_satelitu) + ",";
  json += "\"gps_fix\":" + String(gps.location.isValid() ? "true" : "false") + ",";
  json += "\"alt_ok\":" + String(altOk ? "true" : "false") + ",";
  json += "\"alt\":" + String(altOk ? aktualni_vyska : 0.0f, 1) + ",";
  json += "\"gx\":" + String(gX, 2) + ",\"gy\":" + String(gY, 2) + ",\"gz\":" + String(gZ, 2) + ",";
  json += "\"gtotal\":" + String(gTotal, 2) + ",\"peak_g\":" + String(peakGTotal, 2) + ",";
  json += "\"r0_100\":" + String(v.t0_100, 2) + ",\"r60_100\":" + String(v.t60_100, 2) + ",";
  json += "\"r80_120\":" + String(v.t80_120, 2) + ",\"r100_200\":" + String(v.t100_200, 2) + ",";
  json += "\"r0_200\":" + String(v.t0_200, 2) + ",\"r1_8\":" + String(v.t1_8, 2) + ",";
  json += "\"r1_4\":" + String(v.t1_4, 2) + ",\"rmax\":" + String(v.maxKmh, 1) + ",";
  json += "\"sd_ok\":" + String(sdPripojeno ? "true" : "false") + ",";
  json += "\"recording\":" + String(nahravam ? "true" : "false") + ",";
  json += "\"rec_file\":\"" + aktualniSoubor + "\",\"rec_points\":" + String(pocetBoduZaznamu) + ",";
  json += "\"sta_ip\":\"" + staIp + "\"}";

  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", json);
}

void handleCalibrateApi()    { kalibrujAkcelerometr(); server.sendHeader("Connection", "close"); server.send(200, "application/json", "{\"ok\":true}"); }
void handleResetPeakApi()    { vynulujPeak(); server.sendHeader("Connection", "close"); server.send(200, "application/json", "{\"ok\":true}"); }
void handleRecordToggleApi() { if (nahravam) zastavZaznam(); else spustZaznam(); server.sendHeader("Connection", "close"); server.send(200, "application/json", "{\"ok\":true}"); }

void handleResultsApi()
{
  if (!sdPripojeno || !SD.exists("/vysledky.csv"))
  {
    server.sendHeader("Connection", "close");
    server.send(404, "text/plain; charset=utf-8", "Zatim nejsou ulozeny zadne vysledky.");
    return;
  }
  File f = SD.open("/vysledky.csv", FILE_READ);
  if (!f)
  {
    server.sendHeader("Connection", "close");
    server.send(500, "text/plain; charset=utf-8", "Chyba pri otevirani vysledky.csv.");
    return;
  }
  server.sendHeader("Access-Control-Allow-Origin", "*");
  if (server.hasArg("download"))
    server.sendHeader("Content-Disposition", "attachment; filename=\"vysledky.csv\"");
  server.sendHeader("Connection", "close");
  server.streamFile(f, "text/csv");
  f.close();
}

void handleRunsApi()
{
  String json = "{\"apikey\":\"" + String(MAPY_API_KEY) + "\",\"files\":[";
  if (sdPripojeno)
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
  }
  json += "]}";
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", json);
}

void handleRunFileApi()
{
  if (!sdPripojeno || !server.hasArg("file"))
  {
    server.sendHeader("Connection", "close");
    server.send(400, "text/plain", "Chybi file");
    return;
  }
  String nazev = server.arg("file");
  if (!platnyCsvNazev(nazev) || !SD.exists(nazev))
  {
    server.sendHeader("Connection", "close");
    server.send(404, "text/plain", "Nenalezeno");
    return;
  }
  if (nahravam && nazev == aktualniSoubor)
  {
    server.sendHeader("Connection", "close");
    server.send(409, "text/plain", "Zastav zaznam");
    return;
  }
  File f = SD.open(nazev, FILE_READ);
  if (!f)
  {
    server.sendHeader("Connection", "close");
    server.send(500, "text/plain", "Chyba cteni");
    return;
  }
  if (server.hasArg("download"))
    server.sendHeader("Content-Disposition", "attachment; filename=\"" + nazev.substring(1) + "\"");
  server.sendHeader("Connection", "close");
  server.streamFile(f, "text/csv");
  f.close();
}

void handleDeleteApi()
{
  if (!sdPripojeno || !server.hasArg("file"))
  {
    server.sendHeader("Connection", "close");
    server.send(400, "text/plain", "Chyba");
    return;
  }
  String nazev = server.arg("file");
  if (platnyCsvNazev(nazev) && !(nahravam && nazev == aktualniSoubor)) SD.remove(nazev);
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleDemoApi()
{
  if (!sdPripojeno)
  {
    server.sendHeader("Connection", "close");
    server.send(500, "text/plain", "SD err");
    return;
  }
  File f = SD.open("/demo_trasa.csv", FILE_WRITE);
  if (!f)
  {
    server.sendHeader("Connection", "close");
    server.send(500, "text/plain", "Write err");
    return;
  }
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
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", "{\"ok\":true}");
}

// ==========================================
// 11. VYKRESLOVÁNÍ OLED (JÍZDA / INFO / TITULKY)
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
    if (y > -vyskaRadku && y < SCREEN_HEIGHT)
    {
      display.setCursor(0, y);
      display.print(radkyTitulku[i]);
    }
  }

  if (nahravam)
  {
    display.fillRect(102, 0, 26, 10, WHITE);
    display.setTextColor(BLACK);
    display.setCursor(105, 1);
    display.print("REC");
  }

  display.display();

  titulkyY--;
  if (titulkyY < -(POCET_RADKU_TITULKU * vyskaRadku))
  {
    titulkyY = SCREEN_HEIGHT;
  }
}

void aktualizujOled()
{
  display.clearDisplay();
  display.setTextWrap(false);
  display.setTextColor(WHITE);

  if (obrazovka == OBR_INFO)
  {
    display.setTextSize(1);
    display.setCursor(0, 0);  display.printf("INFO | Sat:%d | SD:%s", pocet_satelitu, sdPripojeno ? "OK" : "ERR");
    display.setCursor(0, 14); display.printf("X:%.2f Y:%.2f Z:%.2f", gX, gY, gZ);
    display.setCursor(0, 26);
    if (vyskaPlatna && isfinite(aktualni_vyska))
      display.printf("Peak:%.2fG Alt:%dm", peakGTotal, (int)roundf(aktualni_vyska));
    else
      display.printf("Peak G: %.2f G", peakGTotal);
    display.setCursor(0, 40); display.print("IP: ");
    display.print(WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : "192.168.4.1");
    display.setCursor(0, 54); display.print("Podrz MODE = zpet");
    display.display();
    return;
  }

  // OBR_JIZDA
  display.setTextSize(3);
  display.setCursor(0, 0);
  display.print((int)aktualni_rychlost);
  display.setTextSize(1);
  display.print(" km/h");

  if (nahravam)
  {
    display.fillRect(102, 0, 26, 11, WHITE);
    display.setTextColor(BLACK);
    display.setCursor(105, 2);
    display.print("REC");
    display.setTextColor(WHITE);
  }
  else if (!sdPripojeno)
  {
    display.setCursor(106, 2);
    display.print("SD!");
  }

  display.setTextSize(1);
  display.setCursor(0, 26);
  display.printf("[%s] G:%.2f", NAZVY_REZIMU[aktualniRezim], gTotal);

  display.setCursor(0, 38);
  display.setTextSize(2);
  if (beziMereni && maPevnyStart && tStart0 >= 0.0f)
  {
    display.print((millis() / 1000.0f) - tStart0, 2);
    display.print(" s");
  }
  else if (beziMereni)
  {
    display.print("MERIM..");
  }
  else
  {
    display.print("0.00 s");
  }

  display.setTextSize(1);
  display.setCursor(0, 56);
  display.printf("Sat:%d | %s", pocet_satelitu, beziMereni ? "Jedu" : "Pripraven");
  display.display();
}

// ==========================================
// 12. REAKCE NA 3 TLAČÍTKA A SERIAL TEST
// ==========================================
void obsluzTlacitka()
{
  uint8_t akceEnter = zkontrolujTlacitko(btnEnter);
  uint8_t akceMode  = zkontrolujTlacitko(btnMode);
  uint8_t akceRec   = zkontrolujTlacitko(btnRec);

  if (akceEnter == 1)
  {
    if (obrazovka == OBR_TITULKY)
    {
      obrazovka = OBR_JIZDA;
      resetujMereni();
    }
    else if (beziMereni && maAsponJedenVysledek(aktVysl))
    {
      dokonciMereni();
    }
    else if (maPosledniVysl)
    {
      pripravTitulky(posledniVysl);
    }
    else
    {
      resetujMereni();
      vynulujPeak();
    }
  }
  else if (akceEnter == 2)
  {
    kalibrujAkcelerometr();
  }

  if (akceMode == 1)
  {
    if (obrazovka == OBR_TITULKY) obrazovka = OBR_JIZDA;
    aktualniRezim = (RezimMereni)((aktualniRezim + 1) % 5);
    resetujMereni();
  }
  else if (akceMode == 2)
  {
    obrazovka = (obrazovka == OBR_INFO) ? OBR_JIZDA : OBR_INFO;
  }

  if (akceRec == 1)
  {
    if (nahravam) zastavZaznam();
    else spustZaznam();
  }
}

void zkontrolujSerialTest()
{
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd == "test")
  {
    strncpy(aktVysl.rezim, "TEST", sizeof(aktVysl.rezim));
    aktVysl.t0_100   = 7.42f;
    aktVysl.t60_100  = 3.18f;
    aktVysl.t80_120  = 4.12f;
    aktVysl.t100_200 = 16.85f;
    aktVysl.t0_200   = 24.27f;
    aktVysl.t1_8     = 9.82f;
    aktVysl.trap1_8  = 118.0f;
    aktVysl.t1_4     = 15.14f;
    aktVysl.trap1_4  = 148.0f;
    aktVysl.maxKmh   = 203.4f;
    aktVysl.peakG    = 0.74f;
    dokonciMereni();
    Serial.println("Spusteny testovaci titulky a zapsano do /vysledky.csv");
  }
}

// ==========================================
// 13. SETUP & LOOP
// ==========================================
void setup()
{
  Serial.begin(115200);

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

  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  sdPripojeno = SD.begin(SD_CS, SPI, 4000000);

  GPS_Serial.begin(9600, SERIAL_8N1, RX_PIN, TX_PIN);

  if (strlen(STA_SSID) > 0) { WiFi.mode(WIFI_AP_STA); WiFi.begin(STA_SSID, STA_PASS); }
  else                      { WiFi.mode(WIFI_AP); }
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.softAP(AP_SSID, AP_PASS);

  resetujMereni();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/map", HTTP_GET, handleMap);
  server.on("/api/telemetry", HTTP_GET, handleTelemetryApi);
  server.on("/api/calibrate", HTTP_POST, handleCalibrateApi);
  server.on("/api/reset-peak", HTTP_POST, handleResetPeakApi);
  server.on("/api/record/toggle", HTTP_POST, handleRecordToggleApi);
  server.on("/api/results", HTTP_GET, handleResultsApi);
  server.on("/api/runs", HTTP_GET, handleRunsApi);
  server.on("/api/run", HTTP_GET, handleRunFileApi);
  server.on("/api/delete", HTTP_POST, handleDeleteApi);
  server.on("/api/demo", HTTP_POST, handleDemoApi);
  server.begin();
}

void loop()
{
  server.handleClient();
  obsluzTlacitka();
  zkontrolujSerialTest();

  while (GPS_Serial.available() > 0)
  {
    if (gps.encode(GPS_Serial.read()))
    {
      if (gps.satellites.isUpdated()) pocet_satelitu = gps.satellites.value();
      if (gps.altitude.isUpdated())
      {
        if (gps.altitude.isValid()) { aktualni_vyska = gps.altitude.meters(); vyskaPlatna = true; }
        else { vyskaPlatna = false; }
      }
      if (gps.speed.isUpdated() && (millis() - posledniGpsKrokMs >= 250))
      {
        posledniGpsKrokMs = millis();
        zpracujKrokJizdy(gps.speed.kmph(), gps.location.isValid(),
                         gps.location.lat(), gps.location.lng());
      }
    }
  }

  unsigned long ted = millis();

  if (ted - posledniMpu >= INTERVAL_MPU_MS)
  {
    posledniMpu = ted;
    ctiAkcelerometr();
  }

  if (nahravam && (ted - posledniLog >= INTERVAL_LOG_MS))
  {
    posledniLog = ted;
    zapisBodNaSD();
  }

  if (obrazovka == OBR_TITULKY)
  {
    if (ted - posledniScrollMs >= INTERVAL_SCROLL_MS)
    {
      posledniScrollMs = ted;
      vykresliTitulky();
    }
  }
  else if (ted - posledniOled >= INTERVAL_OLED_MS)
  {
    posledniOled = ted;
    aktualizujOled();
  }

  if (ted - posledniSerial >= INTERVAL_SERIAL_MS)
  {
    posledniSerial = ted;
    if (Serial && Serial.availableForWrite() >= 64)
    {
      Serial.printf("Rezim:%s | Sat:%d | %.1f km/h | Alt:%dm | G:%.2f | REC:%s\n",
                    NAZVY_REZIMU[aktualniRezim], pocet_satelitu, aktualni_rychlost,
                    vyskaPlatna ? (int)roundf(aktualni_vyska) : 0, gTotal, nahravam ? "ON" : "OFF");
    }
  }
}