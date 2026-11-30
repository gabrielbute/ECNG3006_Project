#pragma once

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Computes CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) for live telemetry packets.
 */
uint16_t crc16_ccitt(const uint8_t *data, size_t len);

/**
 * @brief Computes IEEE 802.3 CRC-32 (poly 0xEDB88320) for SD records and A/B config slots.
 */
uint32_t crc32_calc(const uint8_t *data, size_t len);

/**
 * @brief Computes a salted FNV-1a hash of a PIN string so plaintext PINs are never stored.
 */
uint32_t pinHash(const char *pin);

/**
 * @brief Reads the ATSAMD21 factory 128-bit unique serial number as an 8-char compact device ID
 *        (plus full 32-char hex string option) for Q4 source traceability.
 */
void getDeviceUUID(char *outShort8, size_t shortLen, char *outFull32 = nullptr, size_t fullLen = 0);

/**
 * @brief Formats a Unix epoch timestamp into ISO-8601 UTC string (YYYY-MM-DDTHH:MM:SSZ).
 */
void formatIsoTimestamp(uint32_t epoch, char *outBuf, size_t bufLen);

