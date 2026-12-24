# Tempomessung

Geschwindigkeitsmessung mit ESP32, LD2451 Radarsensor, SD-Kartenmodul und DS3231 Uhrenmodul

## Verdrahtung

| Teil | Pin am Modul | ESP32 |
|---|---|---|
| LD2451 | VIN / GND / TX / RX | VIN / GND / GPIO16 / GPIO17 |
| microSD (SPI) | CS / SCK / MISO / MOSI | GPIO5 / 18 / 19 / 23 |
| DS3231 (optional) | SDA / SCL / VCC | GPIO21 / 22 / 3V3 |

SD-Modul je nach Ausfuehrung mit 3V3 oder 5V (VIN) versorgen. SD-Karte FAT32.

## Flashen

Arduino IDE, Board "ESP32 Dev Module", Core 3.x. Keine Zusatzbibliotheken.
Ordner muss `Tempomessung` heissen (bei "Download ZIP" umbenennen).

## Benutzen

1. Mit WLAN `Tempomessung` verbinden.
2. `http://192.168.4.1` oeffnen. Dabei wird die Uhrzeit vom Handy uebernommen.
3. "CSV herunterladen".

Die Seite zeigt ausserdem die Live-Werte, Statistik (Anzahl, Durchschnitt, Maximum, V85) und die letzten 10 Messungen.
Mindesttempo, Richtung und Empfindlichkeit sind dort einstellbar. "Alle Messdaten loeschen" entfernt die CSV von der SD-Karte.

Ohne DS3231 ist die Uhrzeit nach jedem Stromausfall weg, bis die Seite wieder geoeffnet wurde.
Messungen ohne Uhrzeit stehen als "unbekannt" in der CSV.

## Speichern

Ein Eintrag pro Fahrzeug (Spitzenwert ueber dem Mindesttempo, Standard 15 km/h), zuerst im RAM (der Flash wird geschont), alle 15 Minuten auf die SD-Karte.
Bei Stromausfall gehen die Werte seit der letzten Uebertragung verloren. Ohne SD-Karte bleiben die letzten 2000 im RAM.
Mehrere gleichzeitig erfasste Fahrzeuge ergeben einen Eintrag.
