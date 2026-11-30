#pragma once

#include "types.h"

/**
 * @brief Initializes the mutex-protected runtime configuration with defaults.
 */
void configInit(void);

/**
 * @brief Populates a SystemConfig struct with safe pediatric wheeze defaults.
 */
void configSetDefaults(SystemConfig *cfg);

/**
 * @brief Thread-safe read of the active configuration, applying live DIP-switch overrides.
 */
void configGet(SystemConfig *outCfg);

/**
 * @brief Thread-safe read of the raw stored configuration (without DIP-switch overrides).
 */
void configGetBase(SystemConfig *outCfg);

/**
 * @brief Thread-safe update of the active configuration (recomputes CRC-32).
 */
bool configSet(const SystemConfig *newCfg);

/**
 * @brief Validates magic number and CRC-32 of a loaded SystemConfig struct.
 */
bool configValidate(const SystemConfig *cfg);

/**
 * @brief Reads the 4-bit DIP switch (D6, D7, A3, A4; active LOW) as a 4-bit mask.
 *        Bit 0 (D6)  : Fast demo timer (15 s post-med wait instead of 600 s)
 *        Bit 1 (D7)  : All storage formats (CSV + BIN + JSONL)
 *        Bit 2 (A3)  : 5 s logging interval override
 *        Bit 3 (A4)  : Raw 100 Hz PPG streaming enabled
 */
uint8_t configReadDipMask(void);

/**
 * @brief Returns true if DIP switch 4 (A4) raw streaming mode is active.
 */
bool configDipRawStreamEnabled(void);
