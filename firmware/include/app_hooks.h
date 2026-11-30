#pragma once

#include "types.h"
#include "fsm.h"

/**
 * @brief Hooks implemented in main.cpp to connect FreeRTOS queues and RTCZero
 *        across modules without circular dependencies.
 */
bool        appPostEvent(SystemEvent evt);
bool        appEnqueueLogRequest(const LogRequest &req, uint32_t waitMs);
uint32_t    appGetUnixTime(void);
void        appSetUnixTime(uint32_t epoch);
const char *appGetDeviceUUID(void);
float       appReadBatteryVoltage(void);
void        appGetTimers(uint32_t *epRemS, uint32_t *postWaitRemS, uint32_t *pmRemS);
