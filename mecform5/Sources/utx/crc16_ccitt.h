#ifndef MECFORM_UTX_CRC16_CCITT_H
#define MECFORM_UTX_CRC16_CCITT_H

#include "common.h"

namespace mecbase {
namespace utx {

void crc16_ccitt(uint16_t& crc, uint8_t data);

void crc16_ccitt(uint16_t& crc, const uint8_t* data, int size);

void crc16_ccitt_fast(uint16_t& crc, uint8_t data);

void crc16_ccitt_fast(uint16_t& crc, const uint8_t* data, int size);

} // utx
} // mecbase

#endif // MECFORM_UTX_CRC16_CCITT_H
