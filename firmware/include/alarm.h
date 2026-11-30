#pragma once

#include "types.h"
#include "fsm.h"

/**
 * @brief Initializes LED and piezo buzzer pins to safe OFF states.
 */
void alarmInit(void);

/**
 * @brief Evaluates live vitals against guard-banded pediatric thresholds (Q5).
 *        Updates flags inside v->flags and returns the highest AlarmLevel.
 */
AlarmLevel alarmEvaluate(VitalsSnapshot *v, const SystemConfig &cfg);

/**
 * @brief Silences audible alarms for duration_ms (visual LEDs remain active).
 */
void alarmSilence(uint32_t duration_ms);

/**
 * @brief Clears active silence state (e.g. when entering a new session).
 */
void alarmClearSilence(void);

/**
 * @brief Returns true if audible alarms are currently muted by ACK.
 */
bool alarmIsSilenced(void);

/**
 * @brief Triggers a short one-shot audible chirp/reminder (e.g. 10-min timer ready).
 */
void alarmTriggerReminderBeep(void);

/**
 * @brief Updates PT-2040PO buzzer tone patterns, Green/Yellow/Red LEDs,
 *        and LED_BUILTIN FreeRTOS heartbeat. Called periodically (~100 ms).
 */
void alarmUpdateOutputs(SystemState st, AlarmLevel lvl);
