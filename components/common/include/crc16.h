#pragma once
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * CRC16-CCITT-FALSE:
 *   poly=0x1021, init=0xFFFF, xorout=0x0000, refin=false, refout=false.
 *   Test vector: crc16_ccitt("123456789", 9) == 0x29B1.
 */
uint16_t crc16_ccitt(const void *data, size_t len);

#ifdef __cplusplus
}
#endif
