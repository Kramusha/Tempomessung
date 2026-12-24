// Parser fuer die Datenrahmen des HLK-LD2451
// F4 F3 F2 F1 | Laenge (2 Byte) | Alarm, Anzahl, je Ziel: Winkel, Distanz, Richtung, km/h, SNR | F8 F7 F6 F5
#pragma once
#include <stdint.h>
#include <string.h>

struct Ziel { int winkel; uint8_t distanz; uint8_t richtung; uint8_t kmh; uint8_t snr; };

struct RadarParser {
  static const int MAX_ZIELE = 20;
  Ziel ziele[MAX_ZIELE];
  int anzahl = 0;
  uint8_t buf[2 + 5 * MAX_ZIELE + 4];
  int kopf = 0, lenBytes = 0, pos = 0;
  uint16_t len = 0;

  void reset() { kopf = 0; lenBytes = 0; pos = 0; len = 0; }

  // Ein Byte verarbeiten. true = ein vollstaendiger, gueltiger Rahmen liegt vor.
  bool put(uint8_t b) {
    static const uint8_t H[4] = {0xF4, 0xF3, 0xF2, 0xF1};
    static const uint8_t T[4] = {0xF8, 0xF7, 0xF6, 0xF5};
    if (kopf < 4) {
      if (b == H[kopf]) kopf++;
      else kopf = (b == H[0]) ? 1 : 0;
      return false;
    }
    if (lenBytes < 2) {
      len |= (uint16_t)b << (8 * lenBytes++);
      if (lenBytes == 2 && len + 4 > (int)sizeof(buf)) reset();
      return false;
    }
    buf[pos++] = b;
    if (pos < len + 4) return false;

    bool ok = memcmp(buf + len, T, 4) == 0;
    anzahl = 0;
    if (ok && len >= 2) {
      int n = buf[1];
      if (n > MAX_ZIELE || 2 + 5 * n > len) ok = false;
      else {
        for (int i = 0; i < n; i++) {
          const uint8_t *p = buf + 2 + 5 * i;
          ziele[i] = { (int)p[0] - 0x80, p[1], p[2], p[3], p[4] };
        }
        anzahl = n;
      }
    }
    reset();
    return ok;
  }
};
