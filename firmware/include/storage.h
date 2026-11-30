#pragma once

#include "types.h"

/**
 * @brief Mounts the onboard microSD card (SPI1 / SDCARD_SS_PIN), recovers any
 *        half-written binary log from a power loss (Q6), loads A/B config if valid,
 *        and determines the next session ID.
 * @return true if SD card mounted successfully.
 */
bool storageInit(SystemConfig *loadedCfg, bool *configRestored);

/**
 * @brief Returns true if the microSD card is mounted and available.
 */
bool storageIsReady(void);

/**
 * @brief Returns the next available session ID (incremented per episode).
 */
uint16_t storageAllocSessionId(void);

/**
 * @brief Returns the most recently used session ID.
 */
uint16_t storageGetLastSessionId(void);

/**
 * @brief Saves configuration atomically to alternating CFG_A.BIN / CFG_B.BIN slots (Q6/Q8).
 */
bool storageSaveConfig(SystemConfig *cfg);

/**
 * @brief Opens session files (FAT 8.3 names) for the selected phase & formats and writes headers.
 */
bool storageStartSession(uint16_t sessionId, SessionPhase phase,
                         const SystemConfig &cfg, const char *devUUID);

/**
 * @brief Appends one vitals record to enabled formats and calls flush() after every write (Q2/Q6).
 */
bool storageWriteRecord(const VitalsSnapshot &v, const SystemConfig &cfg);

/**
 * @brief Closes all open session files cleanly.
 */
void storageEndSession(void);

/**
 * @brief Processes a queued LogRequest inside LogTask (sole owner of SD).
 */
void storageHandleRequest(const LogRequest &req, const char *devUUID);

/**
 * @brief Returns the latest computed Episode vs Post-Medication comparison summary.
 */
SessionSummary storageGetLastSummary(void);
