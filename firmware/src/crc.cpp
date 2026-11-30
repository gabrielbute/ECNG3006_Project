#include "crc.h"
#include <stdio.h>
#include <string.h>

uint16_t crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; ++b) {
            if (crc & 0x8000U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

uint32_t crc32_calc(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; ++b) {
            uint32_t mask = (uint32_t)(-(int32_t)(crc & 1UL));
            crc = (crc >> 1) ^ (0xEDB88320UL & mask);
        }
    }
    return ~crc;
}

uint32_t pinHash(const char *pin)
{
    if (!pin) return 0UL;
    // Salted FNV-1a (32-bit) with fixed project salt
    const char *salt = "ECNG3006_MKRZ_";
    uint32_t h = 2166136261UL;
    for (size_t i = 0; salt[i] != '\0'; ++i) {
        h ^= (uint8_t)salt[i];
        h *= 16777619UL;
    }
    for (size_t i = 0; pin[i] != '\0'; ++i) {
        h ^= (uint8_t)pin[i];
        h *= 16777619UL;
    }
    return h;
}

void getDeviceUUID(char *outShort8, size_t shortLen, char *outFull32, size_t fullLen)
{
    // ATSAMD21 datasheet section 9.3.3: 128-bit Serial Number registers
    volatile uint32_t *w0 = (volatile uint32_t *)0x0080A00CUL;
    volatile uint32_t *w1 = (volatile uint32_t *)0x0080A040UL;
    volatile uint32_t *w2 = (volatile uint32_t *)0x0080A044UL;
    volatile uint32_t *w3 = (volatile uint32_t *)0x0080A048UL;

    uint32_t s0 = *w0;
    uint32_t s1 = *w1;
    uint32_t s2 = *w2;
    uint32_t s3 = *w3;

    if (outShort8 && shortLen >= 9) {
        snprintf(outShort8, shortLen, "%08lX", (unsigned long)(s0 ^ s3));
    }
    if (outFull32 && fullLen >= 33) {
        snprintf(outFull32, fullLen, "%08lX%08lX%08lX%08lX",
                 (unsigned long)s0, (unsigned long)s1,
                 (unsigned long)s2, (unsigned long)s3);
    }
}

void formatIsoTimestamp(uint32_t epoch, char *outBuf, size_t bufLen)
{
    if (!outBuf || bufLen < 21) return;

    uint32_t sec  = epoch % 60UL;
    uint32_t min  = (epoch / 60UL) % 60UL;
    uint32_t hour = (epoch / 3600UL) % 24UL;
    uint32_t days = epoch / 86400UL;

    // Civil-from-days algorithm (Howard Hinnant, public domain)
    int32_t z = (int32_t)days + 719468L;
    int32_t era = (z >= 0 ? z : z - 146096L) / 146097L;
    uint32_t doe = (uint32_t)(z - era * 146097L);
    uint32_t yoe = (doe - doe / 1460U + doe / 36524U - doe / 146096U) / 365U;
    int32_t y = (int32_t)yoe + era * 400L;
    uint32_t doy = doe - (365U * yoe + yoe / 4U - yoe / 100U);
    uint32_t mp = (5U * doy + 2U) / 153U;
    uint32_t d = doy - (153U * mp + 2U) / 5U + 1U;
    uint32_t m = mp + (mp < 10U ? 3U : (uint32_t)-9);
    y += (m <= 2U) ? 1 : 0;

    snprintf(outBuf, bufLen, "%04ld-%02lu-%02luT%02lu:%02lu:%02luZ",
             (long)y, (unsigned long)m, (unsigned long)d,
             (unsigned long)hour, (unsigned long)min, (unsigned long)sec);
}

