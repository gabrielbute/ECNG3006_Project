#pragma once

#include <Arduino.h>

// ----------------------------------------------------------------------------
// Session FSM States (Pediatric Wheeze Episode + 10 min Post-Medication)
// ----------------------------------------------------------------------------
typedef enum {
    STATE_SLEEP = 0,       // Low-power standby between sessions
    STATE_CHECK,           // Sensor/SD check & waiting for valid finger placement
    STATE_MEASURE_EP,      // 30 s monitoring during wheezing episode
    STATE_AWAIT_MEDS,      // Waiting for parent to give reliever & press ACK
    STATE_POST_WAIT,       // 10 min low-power countdown after medication
    STATE_MEASURE_PM,      // 30 s post-medication monitoring
    STATE_SUMMARY,         // Episode vs post-med summary display
    STATE_SERVICE,         // Authenticated CLI maintenance/review mode
    STATE_ERROR,           // Hardware fault / unrecoverable error
    STATE_COUNT
} SystemState;

// ----------------------------------------------------------------------------
// Events driving FSM transitions
// ----------------------------------------------------------------------------
typedef enum {
    EVT_NONE = 0,
    EVT_START_BTN,         // Physical START button or CLI 'start'
    EVT_ACK_BTN,           // Physical ACK button or CLI 'ack'
    EVT_CHECK_OK,          // Finger detected & ready
    EVT_FINGER_LOST,       // Finger removed / poor signal during measurement
    EVT_FINGER_OK,         // Finger signal restored
    EVT_PHASE_DONE,        // 30 s measurement (or max_readings) finished
    EVT_POST_TIMER_DONE,   // 10 min post-medication timer elapsed
    EVT_SUMMARY_TIMEOUT,   // Summary auto-return to SLEEP
    EVT_CLI_LOGIN,         // Authenticated CLI session entered
    EVT_CLI_LOGOUT,        // CLI session logged out
    EVT_STOP,              // Abort active session -> SLEEP
    EVT_FAULT,             // Critical hardware error -> ERROR
    EVT_RESET,             // Recover from ERROR -> SLEEP
    EVT_COUNT
} SystemEvent;

void        fsmInit(void);
SystemState fsmGetState(void);
SystemState fsmHandleEvent(SystemEvent evt);
bool        fsmIsMeasuring(SystemState s);

const char *fsmStateName(SystemState s);
const char *fsmEventName(SystemEvent e);
