#ifndef FASTCHG_CRC_H
#define FASTCHG_CRC_H

#include <stdint.h>
#include <stddef.h>

/* UFCS CRC-8: poly=0x29, init=0x00, MSB-first, no xorout */
uint8_t fastchg_crc8_ufcs(const uint8_t *data, size_t len);

/* Generic 8-bit CRC (used by Huawei SCP/FCP/vendor frames) */
uint8_t fastchg_crc8_custom(uint8_t poly, uint8_t init, const uint8_t *data, size_t len);

/* CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF */
uint16_t fastchg_crc16_ccitt(const uint8_t *data, size_t len);

/* USB-PD CRC-32 (IEEE 802.3 reflected): poly=0x04C11DB7, init=0xFFFFFFFF, xorout=0xFFFFFFFF */
uint32_t fastchg_crc32_pd(const uint8_t *data, size_t len);

/* Software reference implementations always available for self-test verification */
uint8_t fastchg_crc8_sw(uint8_t poly, uint8_t init, const uint8_t *data, size_t len);
uint16_t fastchg_crc16_ccitt_sw(const uint8_t *data, size_t len);
uint32_t fastchg_crc32_pd_sw(const uint8_t *data, size_t len);

#endif
