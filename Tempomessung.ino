// Tempomessung v1.1.0
// ESP32 DevKit (WROOM-32) + HLK-LD2451 + microSD-Modul (SPI), optional DS3231 (I2C)
//
// LD2451: VIN->VIN, GND->GND, TX->GPIO16, RX->GPIO17
// SD:     CS->GPIO5, SCK->GPIO18, MISO->GPIO19, MOSI->GPIO23, VCC/GND laut Modul
// DS3231: SDA->GPIO21, SCL->GPIO22, VCC->3V3, GND->GND (optional)

#include <WiFi.h>
#include <WebServer.h>
#include <SPI.h>
#include <SD.h>
#include <Preferences.h>
#include <Wire.h>
#include <sys/time.h>
#include <time.h>
#include "radar.h"

// ---------- Einstellungen ----------
const char *AP_SSID = "Tempomessung";
const char *AP_PASS = "Tempo123!?";
const unsigned long SD_INTERVALL = 15UL * 60UL * 1000UL;
const unsigned long FAHRZEUG_ENDE_MS = 2000;    // so lange kein Ziel = Fahrzeug ist vorbei
const uint8_t RICHTUNG_KOMMT = 0x00;            // laut Protokoll v1.03; falls vertauscht: 0x01

const int PIN_RX = 16, PIN_TX = 17, PIN_SD_CS = 5, PIN_SDA = 21, PIN_SCL = 22;
const char *SDDATEI = "/messungen.csv";         // SD-Karte

WebServer server(80);
RadarParser radar;
Preferences einstellungen;

// Auf der Webseite einstellbar (im Flash, wird nur beim Speichern geschrieben)
int minKmh = 15;          // gespeichert wird nur UEBER diesem Wert
int radarRichtung = 2;    // 0 = nur entfernend, 1 = nur kommend, 2 = beide
int trefferAnzahl = 1;    // 1..10, hoeher = weniger Fehlmessungen
int snrStufe = 4;         // 3..8, hoeher = unempfindlicher

// Statistik und letzte Messungen
uint32_t histogramm[256];
String letzte[10];
int letzteAnzahl = 0;

// Live-Anzeige
Ziel liveZiel;
unsigned long liveZeit = 0;

bool sdOk = false, rtcOk = false, zeitOk = false;
unsigned long letzteSicherung = 0, letzterTreffer = 0;
int maxKmh = 0;                  // Spitzenwert des laufenden Fahrzeugs
uint8_t maxRichtung = 0;
time_t maxZeit = 0;

// Zwischenspeicher im RAM (Ringpuffer). Bei Stromausfall gehen diese Werte verloren.
struct Messung { time_t zeit; uint8_t kmh; uint8_t richtung; };
const int PUFFER_MAX = 2000;
Messung puffer[PUFFER_MAX];
int pufferStart = 0, pufferAnzahl = 0;

// ---------- Uhrzeit ----------
// Die Uhr laeuft in Ortszeit (ohne Zeitzonen-Umrechnung).
uint8_t bcd2bin(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
uint8_t bin2bcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }

void setzeSystemzeit(time_t t) {
  timeval tv = { t, 0 };
  settimeofday(&tv, nullptr);
  zeitOk = true;
}

void rtcLesen() {
  Wire.beginTransmission(0x68);
  Wire.write(0x0F);                                   // Statusregister
  if (Wire.endTransmission() != 0 || Wire.requestFrom(0x68, 1) != 1) return;
  rtcOk = true;
  if (Wire.read() & 0x80) return;                     // Uhr stand still -> Zeit ungueltig
  Wire.beginTransmission(0x68);
  Wire.write(0x00);
  Wire.endTransmission();
  if (Wire.requestFrom(0x68, 7) != 7) return;
  struct tm t = {};
  t.tm_sec  = bcd2bin(Wire.read() & 0x7F);
  t.tm_min  = bcd2bin(Wire.read());
  t.tm_hour = bcd2bin(Wire.read() & 0x3F);
  Wire.read();                                        // Wochentag
  t.tm_mday = bcd2bin(Wire.read());
  t.tm_mon  = bcd2bin(Wire.read() & 0x1F) - 1;
  t.tm_year = bcd2bin(Wire.read()) + 100;
  setzeSystemzeit(mktime(&t));
}

void rtcSchreiben(time_t jetzt) {
  if (!rtcOk) return;
  struct tm t;
  gmtime_r(&jetzt, &t);
  Wire.beginTransmission(0x68);
  Wire.write(0x00);
  Wire.write(bin2bcd(t.tm_sec));
  Wire.write(bin2bcd(t.tm_min));
  Wire.write(bin2bcd(t.tm_hour));
  Wire.write(t.tm_wday + 1);
  Wire.write(bin2bcd(t.tm_mday));
  Wire.write(bin2bcd(t.tm_mon + 1));
  Wire.write(bin2bcd(t.tm_year - 100));
  Wire.endTransmission();
  Wire.beginTransmission(0x68);                       // "Uhr stand still"-Flag loeschen
  Wire.write(0x0F);
  Wire.write(0x00);
  Wire.endTransmission();
}

// ---------- Speichern ----------
void csvZeile(const Messung &m, char *zeile, size_t groesse) {
  char datum[11] = "unbekannt", uhr[9] = "";
  if (m.zeit > 0) {
    struct tm t;
    gmtime_r(&m.zeit, &t);
    strftime(datum, sizeof(datum), "%d.%m.%Y", &t);
    strftime(uhr, sizeof(uhr), "%H:%M:%S", &t);
  }
  snprintf(zeile, groesse, "%s;%s;%d;%s\n", datum, uhr, m.kmh,
           m.richtung == RICHTUNG_KOMMT ? "kommend" : "entfernend");
}

void merken(const String &zeile, int kmh) {
  if (kmh > 0 && kmh < 256) histogramm[kmh]++;
  for (int i = 9; i > 0; i--) letzte[i] = letzte[i - 1];
  letzte[0] = zeile;
  letzte[0].trim();
  if (letzteAnzahl < 10) letzteAnzahl++;
}

void speichern() {
  if (pufferAnzahl == PUFFER_MAX) {          // voll (SD fehlt): aeltesten Wert verwerfen
    pufferStart = (pufferStart + 1) % PUFFER_MAX;
    pufferAnzahl--;
  }
  Messung m = { maxZeit, (uint8_t)maxKmh, maxRichtung };
  puffer[(pufferStart + pufferAnzahl++) % PUFFER_MAX] = m;
  char zeile[64];
  csvZeile(m, zeile, sizeof(zeile));
  merken(zeile, maxKmh);
  Serial.print(zeile);
}

bool sdStarten() {
  SD.end();
  sdOk = SD.begin(PIN_SD_CS);
  return sdOk;
}

// RAM-Puffer an die SD-Datei anhaengen. Entfernt wird nur, was geschrieben wurde.
void sichereAufSD() {
  if (pufferAnzahl == 0 || !sdStarten()) return;
  File ziel = SD.open(SDDATEI, FILE_APPEND);
  if (!ziel) { sdOk = false; return; }
  char zeile[64];
  while (pufferAnzahl > 0) {
    csvZeile(puffer[pufferStart], zeile, sizeof(zeile));
    if (ziel.print(zeile) != strlen(zeile)) { sdOk = false; break; }
    ziel.flush();
    if (ziel.getWriteError()) { sdOk = false; break; }
    pufferStart = (pufferStart + 1) % PUFFER_MAX;
    pufferAnzahl--;
  }
  ziel.close();
}

// Beim Start Statistik und letzte Messungen von der SD-Karte einlesen
void ladeVonSD() {
  if (!sdOk) return;
  File f = SD.open(SDDATEI, "r");
  while (f && f.available()) {
    String zeile = f.readStringUntil('\n');
    int a = zeile.indexOf(';'), b = zeile.indexOf(';', a + 1);
    if (a > 0 && b > a) merken(zeile, zeile.substring(b + 1).toInt());
  }
  if (f) f.close();
}

// ---------- Radar ----------
void radarBefehl(uint16_t befehl, const uint8_t *wert, uint8_t n) {
  const uint8_t kopf[] = {0xFD, 0xFC, 0xFB, 0xFA, (uint8_t)(n + 2), 0,
                          (uint8_t)(befehl & 0xFF), (uint8_t)(befehl >> 8)};
  const uint8_t ende[] = {0x04, 0x03, 0x02, 0x01};
  Serial2.write(kopf, sizeof(kopf));
  if (n) Serial2.write(wert, n);
  Serial2.write(ende, sizeof(ende));
  delay(100);
}

void radarEinrichten() {
  const uint8_t ein[] = {0x01, 0x00};
  const uint8_t param[] = {100, (uint8_t)radarRichtung, 5, 1};   // 100 m, ab 5 km/h, 1 s
  const uint8_t empf[] = {(uint8_t)trefferAnzahl, (uint8_t)snrStufe, 0, 0};
  radarBefehl(0x00FF, ein, 2);
  radarBefehl(0x0002, param, 4);
  radarBefehl(0x0003, empf, 4);
  radarBefehl(0x00FE, nullptr, 0);
  while (Serial2.available()) Serial2.read();  // Antworten verwerfen
}

// Ein Eintrag pro Fahrzeug: hoechste Geschwindigkeit, bis 2 s lang nichts mehr kommt.
void radarAuswerten() {
  while (Serial2.available()) {
    if (!radar.put(Serial2.read())) continue;
    for (int i = 0; i < radar.anzahl; i++) {
      const Ziel &z = radar.ziele[i];
      if (millis() - liveZeit > 200 || z.kmh >= liveZiel.kmh) {
        liveZiel = z;
        liveZeit = millis();
      }
      if (z.kmh <= minKmh) continue;
      letzterTreffer = millis();
      if (z.kmh > maxKmh) {
        maxKmh = z.kmh;
        maxRichtung = z.richtung;
        maxZeit = zeitOk ? time(nullptr) : 0;
      }
    }
  }
  if (maxKmh > 0 && millis() - letzterTreffer > FAHRZEUG_ENDE_MS) {
    speichern();
    maxKmh = 0;
  }
}

// ---------- Webseite ----------
const char SEITE[] PROGMEM = R"HTML(<!doctype html><html lang="de"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Tempomessung</title>
<style>body{font-family:sans-serif;max-width:420px;margin:20px auto;padding:0 16px}
h1,h2{text-align:center}h2{font-size:1.1em;margin-top:28px}
#live{font-size:3em;text-align:center;margin:0}#info{text-align:center;color:#666}
.k{display:grid;grid-template-columns:1fr 1fr;gap:8px}.k div{background:#eef;border-radius:8px;padding:10px;text-align:center}
.k b{display:block;font-size:1.6em}table{width:100%;border-collapse:collapse;font-size:.9em}td{padding:4px;border-bottom:1px solid #ddd}
a,button{display:block;box-sizing:border-box;width:100%;background:#1565c0;color:#fff;padding:14px;border:0;border-radius:10px;text-align:center;text-decoration:none;font-size:1.1em;margin:10px 0}
label{display:block;margin:10px 0}input,select{width:100%;padding:8px;font-size:1em;box-sizing:border-box}
#s{white-space:pre-line;line-height:1.6;color:#444}.rot{background:#b71c1c}</style></head><body>
<h1>Tempomessung</h1><p id="live">--</p><p id="info">kein Fahrzeug</p>
<h2>Statistik</h2><div class="k">
<div><b id="anz">0</b>Fahrzeuge</div><div><b id="avg">0</b>&Oslash; km/h</div>
<div><b id="max">0</b>Maximum km/h</div><div><b id="v85">0</b>V85 km/h</div></div>
<h2>Letzte 10 Messungen</h2><table id="t"></table>
<a href="/download">CSV herunterladen</a>
<h2>Einstellungen</h2><form id="f">
<label>Speichern ab mehr als (km/h)<input name="min" type="number" min="5" max="120" required></label>
<label>Richtung<select name="r"><option value="2">beide</option><option value="1">nur kommend</option><option value="0">nur entfernend</option></select></label>
<label>Ausl&ouml;sungen bis zur Meldung (1-10)<input name="n" type="number" min="1" max="10" required></label>
<label>Signalschwelle (3-8, h&ouml;her = unempfindlicher)<input name="snr" type="number" min="3" max="8" required></label>
<button>Einstellungen speichern</button></form>
<button class="rot" id="del">Alle Messdaten l&ouml;schen</button>
<p id="s"></p>
<script>
const $=i=>document.getElementById(i),n=new Date(),t=Math.floor(n.getTime()/1000)-n.getTimezoneOffset()*60;
let geladen=false;
async function s(){try{const d=await(await fetch('/status')).json();
$('live').textContent=d.live?d.live.kmh+' km/h':'--';
$('info').textContent=d.live?d.live.m+' m, '+d.live.r+', Signal '+d.live.snr:'kein Fahrzeug';
for(const k of ['anz','avg','max','v85'])$(k).textContent=d[k];
$('t').replaceChildren(...d.letzte.map(z=>{const tr=document.createElement('tr');for(const x of z.split(';')){const c=document.createElement('td');c.textContent=x;tr.append(c)}return tr}));
$('s').textContent='Uhrzeit: '+d.zeit+'\nSD-Karte: '+d.sd+'\nRTC: '+d.rtc+'\nNoch nicht auf SD: '+d.offen;
if(!geladen){geladen=true;const f=$('f');for(const k of ['min','r','n','snr'])f[k].value=d.e[k]}}catch(e){}
setTimeout(s,1000)}
$('f').onsubmit=async e=>{e.preventDefault();const r=await fetch('/einstellungen',{method:'POST',body:new URLSearchParams(new FormData($('f')))});alert(await r.text())};
$('del').onclick=async()=>{if(!confirm('Wirklich alle Messdaten löschen? Vorher CSV herunterladen!'))return;const r=await fetch('/loeschen',{method:'POST'});alert(await r.text())};
fetch('/zeit?t='+t,{method:'POST'}).finally(s);
</script></body></html>)HTML";

void seite() { server.send_P(200, "text/html", SEITE); }

void status() {
  char z[24] = "nicht gestellt";
  if (zeitOk) {
    time_t jetzt = time(nullptr);
    struct tm t;
    gmtime_r(&jetzt, &t);
    strftime(z, sizeof(z), "%d.%m.%Y %H:%M:%S", &t);
  }
  uint32_t anz = 0, summe = 0;
  int hoechst = 0, v85 = 0;
  for (int v = 0; v < 256; v++) {
    if (!histogramm[v]) continue;
    anz += histogramm[v];
    summe += histogramm[v] * v;
    hoechst = v;
  }
  uint32_t bisher = 0, ziel = (anz * 85 + 99) / 100;   // 85 % aufgerundet
  for (int v = 0; v < 256 && anz; v++) {
    bisher += histogramm[v];
    if (bisher >= ziel) { v85 = v; break; }
  }

  String j = String("{\"zeit\":\"") + z + "\",\"sd\":\"" + (sdOk ? "OK" : "FEHLT / Fehler") +
             "\",\"rtc\":\"" + (rtcOk ? "OK" : "nicht vorhanden") + "\",\"offen\":" + pufferAnzahl +
             ",\"anz\":" + anz + ",\"avg\":" + (anz ? (summe + anz / 2) / anz : 0) +
             ",\"max\":" + hoechst + ",\"v85\":" + v85 + ",\"live\":";
  if (liveZeit && millis() - liveZeit < 1500)
    j += String("{\"kmh\":") + liveZiel.kmh + ",\"m\":" + liveZiel.distanz + ",\"r\":\"" +
         (liveZiel.richtung == RICHTUNG_KOMMT ? "kommend" : "entfernend") + "\",\"snr\":" + liveZiel.snr + "}";
  else j += "null";
  j += String(",\"e\":{\"min\":") + minKmh + ",\"r\":" + radarRichtung + ",\"n\":" + trefferAnzahl +
       ",\"snr\":" + snrStufe + "},\"letzte\":[";
  for (int i = 0; i < letzteAnzahl; i++) {
    if (i) j += ",";
    String e = letzte[i];
    e.replace("\\", "");
    e.replace("\"", "");
    j += "\"" + e + "\"";
  }
  j += "]}";
  server.send(200, "application/json; charset=utf-8", j);
}

void einstellungenLaden() {
  einstellungen.begin("tempo", false);
  minKmh = einstellungen.getInt("min", minKmh);
  radarRichtung = einstellungen.getInt("r", radarRichtung);
  trefferAnzahl = einstellungen.getInt("n", trefferAnzahl);
  snrStufe = einstellungen.getInt("snr", snrStufe);
}

void einstellungenSpeichern() {
  if (!server.hasArg("min") || !server.hasArg("r") || !server.hasArg("n") || !server.hasArg("snr")) {
    server.send(400, "text/plain", "Angaben fehlen");
    return;
  }
  minKmh = constrain(server.arg("min").toInt(), 5, 120);
  radarRichtung = constrain(server.arg("r").toInt(), 0, 2);
  trefferAnzahl = constrain(server.arg("n").toInt(), 1, 10);
  snrStufe = constrain(server.arg("snr").toInt(), 3, 8);
  einstellungen.putInt("min", minKmh);
  einstellungen.putInt("r", radarRichtung);
  einstellungen.putInt("n", trefferAnzahl);
  einstellungen.putInt("snr", snrStufe);
  radarEinrichten();
  server.send(200, "text/plain; charset=utf-8", "Gespeichert");
}

void loeschen() {
  if (!sdStarten() || (SD.exists(SDDATEI) && !SD.remove(SDDATEI))) {
    sdOk = false;
    server.send(500, "text/plain; charset=utf-8", "SD-Karte nicht erreichbar, nichts geloescht");
    return;
  }
  pufferStart = pufferAnzahl = letzteAnzahl = 0;
  maxKmh = 0;
  memset(histogramm, 0, sizeof(histogramm));
  server.send(200, "text/plain; charset=utf-8", "Alle Messdaten geloescht");
}

void zeitStellen() {
  time_t t = (time_t)strtoul(server.arg("t").c_str(), nullptr, 10);
  if (t > 1700000000) { setzeSystemzeit(t); rtcSchreiben(t); }
  server.send(200, "text/plain", "ok");
}

void sendeDatei(File f) {
  char block[512];
  while (f && f.available()) {
    size_t n = f.read((uint8_t *)block, sizeof(block));
    if (n == 0) break;
    server.sendContent(block, n);
    radarAuswerten();                       // waehrend des Downloads weitermessen
  }
  if (f) f.close();
}

void download() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Content-Disposition", "attachment; filename=\"tempomessung.csv\"");
  server.send(200, "text/csv; charset=utf-8", "");
  server.sendContent("Datum;Uhrzeit;Geschwindigkeit_kmh;Richtung\n");
  if (sdStarten()) sendeDatei(SD.open(SDDATEI, "r"));
  char zeile[64];                            // noch nicht auf SD uebertragene Werte
  for (int i = 0; i < pufferAnzahl; i++) {
    csvZeile(puffer[(pufferStart + i) % PUFFER_MAX], zeile, sizeof(zeile));
    server.sendContent(zeile);
  }
  server.sendContent("");
}

// ---------- Start ----------
void setup() {
  Serial.begin(115200);
  Serial2.setRxBufferSize(2048);
  Serial2.begin(115200, SERIAL_8N1, PIN_RX, PIN_TX);
  Wire.begin(PIN_SDA, PIN_SCL);
  rtcLesen();
  sdStarten();
  ladeVonSD();
  einstellungenLaden();
  radarEinrichten();

  WiFi.persistent(false);                   // WLAN-Daten nicht in den Flash schreiben
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", seite);
  server.on("/status", status);
  server.on("/zeit", HTTP_POST, zeitStellen);
  server.on("/download", download);
  server.on("/einstellungen", HTTP_POST, einstellungenSpeichern);
  server.on("/loeschen", HTTP_POST, loeschen);
  server.begin();
  Serial.println(WiFi.softAPIP());
}

void loop() {
  server.handleClient();
  radarAuswerten();
  if (millis() - letzteSicherung >= SD_INTERVALL) {
    letzteSicherung = millis();
    sichereAufSD();
  }
}
