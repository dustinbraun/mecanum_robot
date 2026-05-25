#ifndef MECFORM_UTX_CCP_H
#define MECFORM_UTX_CCP_H

#include "common.h"
#include "crc16_ccitt.h"

namespace mecbase {
namespace utx {

// Kodiert ein Byte Paket nach dem COBS-Verfahren.
// in: Das aktuell zu kodierende Byte.
// out: Dort wird das kodierte Byte gepseichert.
// zero: Zeigt auf das letzte 0-Byte.
inline void cobs_encode(uint8_t in, uint8_t* out, uint8_t*& zero) {
  // Sicherstellen, dass out und zero auf etwas zeigen.
  assert(out);
  assert(zero);
  // Soll ein 0-Byte kodiert werden.
  if (in == 0) {
    // In das letzte kodierte 0-Byte die Anzahl der Bytes bis zu diesem 0-Byte eintragen.
    *zero = static_cast<uint8_t>(out - zero);
    zero = out; // Das akuelle 0-Byte wird zu dem letzten 0-Byte.
  }
  else {
    // Keine Kodierung nötig, nur kopieren.
    *out = in;
  }
}

// Berechnet den CRC-16 CCITT Wert eines Pakets, und kodiert es zusammen mit dem CRC-Wert nach dem COBS-Verfahren.
// Die Paketgrenzen (0-Bytes) werden mit der Funktion bereits eingefügt.
// in: Die zu kodierenden Bytes.
// in_size: Die Anzahl der zu kodierenden Bytes.
// out: Dort werden die kodierten Bytes gespeichert.
// Rückgabewert: Die Größe des kodierten Pakets. Im Fehlerfall wird der Wert -1 zurückgegeben.
inline int ccp_encode(const uint8_t* in, int in_size, uint8_t* out) {
  // Sicherstellen, dass in und out auf etwas zeigen.
  assert(in);
  assert(out);
  // Überprüfen, ob die Größe des zu kodierenden Paktes OK ist.
  if (in_size >= 1 && in_size <= 252) {
    // Es wird ein CRC-Startwert von 0xFFFF verwendet.
    uint16_t crc = 0xFFFF;
    // CRC-Wert berechnet.
    crc16_ccitt_fast(crc, in, in_size);
    // Gleich am Anfang des Pakets wird ein 0-Byte eingefügt.
    // Dadurch wird sichergestellt, dass alle Fehler vor dem Senden dieses Pakets
    // keine Auswirkungen auf das Paket haben.
    *out = 0;
    out++;
    uint8_t* zero = out;
    out++;
    const uint8_t* in_end = in + in_size;
    while (in != in_end) {
      cobs_encode(*in, out, zero);
      in++;
      out++;
    }
    cobs_encode(reinterpret_cast<uint8_t*>(&crc)[1], out, zero);
    out++;
    cobs_encode(reinterpret_cast<uint8_t*>(&crc)[0], out, zero);
    out++;
    *out = 0;
    *zero = static_cast<uint8_t>(out - zero);
    return in_size + 5;
  }
  return -1;
}

// Dekodiert das Byte entsprechend dem COBS-Verfahren.
// in: Das zu dekodierende Byte
// to_zero: Die Anzahl der Bytes bis ein 0-Byte erwartet wird.
inline uint8_t cobs_decode(uint8_t in, uint8_t& to_zero) {
  // Sicherstellen, dass in niemals den Wert 0 hat.
  // In einem kodierten Paket dürfen (bis auf die Paketgrenzen) keine 0-Bytes vorkommen.
  assert(in != 0);
  to_zero--;
  // Wird nun ein 0-Byte erwartet?
  if (to_zero == 0) {
    to_zero = in;
    return 0;
  }
  return in;
}

// Dekodiert ein Paket entsprechend dem COBS-Verfahren. Anschließend wird der CRC-Wert aus dem dekodierten Paket berechnet.
// Das zu dekodierende Paket ohne Paketgrenzen (0-Bytes). Die Paketgrenzen werden implizit durch den Parameter in_size angegeben.
// in_size: Anzahl der Bytes des zu dekodierenden Pakets.
// out: Dort wird das dekodierte Paket gespeichert.
// Rückgabewert: Die Größe des dekodierten Pakets. Im Fehlerfall wird -1 zurückgegeben.
inline int ccp_decode(const uint8_t* in, int in_size, uint8_t* out) {
  assert(in);
  assert(out);
  if (in_size >= 4 && in_size <= 254) {
    uint8_t to_zero = *in;
    in++;
    uint16_t crc = 0xFFFF;
    const uint8_t* out_end = out + in_size - 3;
    while (out != out_end) {
      *out = cobs_decode(*in, to_zero);
      crc16_ccitt_fast(crc, *out);
      in++;
      out++;
    }
    crc16_ccitt(crc, cobs_decode(*in, to_zero));
    in++;
    crc16_ccitt(crc, cobs_decode(*in, to_zero));
    if (to_zero == 1) {
      if (crc == 0) {
        return in_size - 3;
      }
    }
  }
  return -1;
}

} // utx
} // mecbase

#endif // MECFORM_UTX_CCP_H
