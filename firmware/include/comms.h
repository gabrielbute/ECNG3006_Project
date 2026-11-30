#pragma once

#include "types.h"
#include "fsm.h"

/**
 * @brief Initializes USB CDC Serial and CH340 UART Serial1 (D13/D14) + serial mutex.
 */
void commsInit(void);

/**
 * @brief Thread-safe line print to both USB Serial and CH340 Serial1.
 */
void commsPrintLine(const char *line);

/**
 * @brief Thread-safe printf-style line output to both Serial ports.
 */
void commsPrintf(const char *fmt, ...);

/**
 * @brief Formats and transmits a verifiable $VIT telemetry packet with CRC-16 (Q4):
 *        $VIT,<devID>,<patientID>,<seq>,<ISO-time>,<phase>,<HR>,<SpO2>,<RR>,<flags>*<CRC16>
 */
void commsSendVitalsPacket(const VitalsSnapshot &v, const SystemConfig &cfg, const char *devUUID);

/**
 * @brief Streams a 100 Hz raw optical sample ($RAW,<ms>,<ir>,<red>) for Q1 calibration.
 */
void commsSendRawSample(uint16_t ir, uint16_t red, uint32_t timestamp_ms);

/**
 * @brief Polls incoming bytes on Serial and Serial1 and executes authenticated CLI commands (Q4/Q7/Q8).
 */
void commsPollCli(void);

/**
 * @brief Returns true if an authenticated CLI session is active and not timed out.
 */
bool commsIsAuthenticated(void);

/**
 * @brief Returns true if software simulation mode ('sim on') is active.
 */
bool commsIsSimEnabled(void);

/**
 * @brief Returns true if raw streaming mode ('raw on' or DIP4) is active.
 */
bool commsIsRawStreamEnabled(void);
