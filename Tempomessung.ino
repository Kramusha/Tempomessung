// Tempomessung v1.0.1
// ESP32 DevKit (WROOM-32) + HLK-LD2451 + microSD-Modul (SPI), optional DS3231 (I2C)
//
// LD2451: VIN->VIN, GND->GND, TX->GPIO16, RX->GPIO17
// SD:     CS->GPIO5, SCK->GPIO18, MISO->GPIO19, MOSI->GPIO23, VCC/GND laut Modul
// DS3231: SDA->GPIO21, SCL->GPIO22, VCC->3V3, GND->GND (optional)

#include <WiFi.h>
#include <WebServer.h>
#include <SPI.h>
#include <SD.h>
#include <Wire.h>
#include <sys/time.h>
#include <time.h>
#include "radar.h"

// ---------- Einstellungen ----------
const char *AP_SSID = "Tempomessung";
const char *AP_PASS = "Tempo123!?";
const int   MIN_KMH = 15;                       // gespeichert wird nur UEBER diesem Wert
const unsigned long SD_INTERVALL = 15UL * 60UL * 1000UL;
const unsigned long FAHRZEUG_ENDE_MS = 2000;    // so lange kein Ziel = Fahrzeug ist vorbei
const uint8_t RICHTUNG_KOMMT = 0x00;            // laut Protokoll v1.03; falls vertauscht: 0x01

const int PIN_RX = 16, PIN_TX = 17, PIN_SD_CS = 5, PIN_SDA = 21, PIN_SCL = 22;
const char *SDDATEI = "/messungen.csv";         // SD-Karte

WebServer server(80);
RadarParser radar;

bool sdOk = false, rtcOk = false, zeitOk = false;
unsigned long letzteSicherung = 0, letzterTreffer = 0;
int maxKmh = 0;                  // Spitzenwert des laufenden Fahrzeugs
uint8_t maxRichtung = 0;
time_t maxZeit = 0;
String letzteMessung = "noch keine";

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

void speichern() {
  if (pufferAnzahl == PUFFER_MAX) {          // voll (SD fehlt): aeltesten Wert verwerfen
    pufferStart = (pufferStart + 1) % PUFFER_MAX;
    pufferAnzahl--;
  }
  Messung m = { maxZeit, (uint8_t)maxKmh, maxRichtung };
  puffer[(pufferStart + pufferAnzahl++) % PUFFER_MAX] = m;
  char zeile[64];
  csvZeile(m, zeile, sizeof(zeile));
  letzteMessung = zeile;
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
  const uint8_t param[] = {100, 0x02, 5, 1};   // 100 m, beide Richtungen, ab 5 km/h, 1 s
  radarBefehl(0x00FF, ein, 2);
  radarBefehl(0x0002, param, 4);
  radarBefehl(0x00FE, nullptr, 0);
  while (Serial2.available()) Serial2.read();  // Antworten verwerfen
}

// Ein Eintrag pro Fahrzeug: hoechste Geschwindigkeit, bis 2 s lang nichts mehr kommt.
void radarAuswerten() {
  while (Serial2.available()) {
    if (!radar.put(Serial2.read())) continue;
    for (int i = 0; i < radar.anzahl; i++) {
      const Ziel &z = radar.ziele[i];
      if (z.kmh <= MIN_KMH) continue;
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
<style>body{font-family:sans-serif;max-width:420px;margin:30px auto;padding:0 16px;text-align:center}
a{display:block;background:#1565c0;color:#fff;padding:18px;border-radius:10px;text-decoration:none;font-size:1.2em}
p{line-height:1.7;white-space:pre-line}</style></head><body><h1>Tempomessung</h1>
<p id="s">lade ...</p><a href="/download">CSV herunterladen</a>
<script>
const n=new Date(),t=Math.floor(n.getTime()/1000)-n.getTimezoneOffset()*60;
function s(){fetch('/status').then(r=>r.text()).then(x=>document.getElementById('s').textContent=x)}
fetch('/zeit?t='+t,{method:'POST'}).then(s);setInterval(s,3000);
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
  String s = String("Uhrzeit: ") + z +
             "\nSD-Karte: " + (sdOk ? "OK" : "FEHLT / Fehler") +
             "\nRTC: " + (rtcOk ? "OK" : "nicht vorhanden") +
             "\nNoch nicht auf SD: " + pufferAnzahl +
             "\nLetzte Messung: " + letzteMessung;
  server.send(200, "text/plain; charset=utf-8", s);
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
  radarEinrichten();

  WiFi.persistent(false);                   // WLAN-Daten nicht in den Flash schreiben
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", seite);
  server.on("/status", status);
  server.on("/zeit", HTTP_POST, zeitStellen);
  server.on("/download", download);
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
