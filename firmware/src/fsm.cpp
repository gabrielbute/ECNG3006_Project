#include "fsm.h"
#include "pins.h"

static volatile SystemState currentState = STATE_SLEEP;

static void onEnter(SystemState s)
{
    switch (s) {
        case STATE_CHECK:
        case STATE_MEASURE_EP:
        case STATE_MEASURE_PM:
            // Enable analog front-end power rail during sensing states
            digitalWrite(PIN_AFE_EN, HIGH);
            break;

        case STATE_SLEEP:
        case STATE_AWAIT_MEDS:
        case STATE_POST_WAIT:
        case STATE_SUMMARY:
        case STATE_SERVICE:
        case STATE_ERROR:
            digitalWrite(PIN_AFE_EN, LOW);
            break;

        default:
            break;
    }
}

static void onExit(SystemState s)
{
    (void)s;
}

static SystemState nextState(SystemState s, SystemEvent e)
{
    if (e == EVT_FAULT) {
        return STATE_ERROR;
    }

    switch (s) {
        case STATE_SLEEP:
            if (e == EVT_START_BTN) return STATE_CHECK;
            if (e == EVT_CLI_LOGIN) return STATE_SERVICE;
            break;

        case STATE_CHECK:
            if (e == EVT_CHECK_OK)  return STATE_MEASURE_EP;
            if (e == EVT_STOP)      return STATE_SLEEP;
            break;

        case STATE_MEASURE_EP:
            if (e == EVT_PHASE_DONE) return STATE_AWAIT_MEDS;
            if (e == EVT_STOP)       return STATE_SLEEP;
            break;

        case STATE_AWAIT_MEDS:
            if (e == EVT_ACK_BTN)    return STATE_POST_WAIT;
            if (e == EVT_START_BTN)  return STATE_POST_WAIT;
            if (e == EVT_STOP)       return STATE_SLEEP;
            break;

        case STATE_POST_WAIT:
            if (e == EVT_POST_TIMER_DONE) return STATE_MEASURE_PM;
            if (e == EVT_START_BTN)       return STATE_MEASURE_PM; // Manual early start
            if (e == EVT_STOP)            return STATE_SLEEP;
            break;

        case STATE_MEASURE_PM:
            if (e == EVT_PHASE_DONE) return STATE_SUMMARY;
            if (e == EVT_STOP)       return STATE_SLEEP;
            break;

        case STATE_SUMMARY:
            if (e == EVT_SUMMARY_TIMEOUT || e == EVT_ACK_BTN || e == EVT_STOP) {
                return STATE_SLEEP;
            }
            if (e == EVT_START_BTN)  return STATE_CHECK;
            if (e == EVT_CLI_LOGIN)  return STATE_SERVICE;
            break;

        case STATE_SERVICE:
            if (e == EVT_CLI_LOGOUT || e == EVT_STOP) return STATE_SLEEP;
            if (e == EVT_START_BTN) return STATE_CHECK;
            break;

        case STATE_ERROR:
            if (e == EVT_RESET || e == EVT_ACK_BTN) return STATE_SLEEP;
            break;

        default:
            break;
    }
    return s;
}

void fsmInit(void)
{
    currentState = STATE_SLEEP;
    onEnter(currentState);
}

SystemState fsmGetState(void)
{
    return currentState;
}

bool fsmIsMeasuring(SystemState s)
{
    return (s == STATE_MEASURE_EP || s == STATE_MEASURE_PM);
}

SystemState fsmHandleEvent(SystemEvent evt)
{
    SystemState next = nextState(currentState, evt);
    if (next != currentState) {
        onExit(currentState);
        currentState = next;
        onEnter(currentState);
    }
    return currentState;
}

const char *fsmStateName(SystemState s)
{
    switch (s) {
        case STATE_SLEEP:      return "SLEEP";
        case STATE_CHECK:      return "CHECK";
        case STATE_MEASURE_EP: return "MEASURE_EP";
        case STATE_AWAIT_MEDS: return "AWAIT_MEDS";
        case STATE_POST_WAIT:  return "POST_WAIT";
        case STATE_MEASURE_PM: return "MEASURE_PM";
        case STATE_SUMMARY:    return "SUMMARY";
        case STATE_SERVICE:    return "SERVICE";
        case STATE_ERROR:      return "ERROR";
        default:               return "UNKNOWN";
    }
}

const char *fsmEventName(SystemEvent e)
{
    switch (e) {
        case EVT_START_BTN:       return "START_BTN";
        case EVT_ACK_BTN:         return "ACK_BTN";
        case EVT_CHECK_OK:        return "CHECK_OK";
        case EVT_FINGER_LOST:     return "FINGER_LOST";
        case EVT_FINGER_OK:       return "FINGER_OK";
        case EVT_PHASE_DONE:      return "PHASE_DONE";
        case EVT_POST_TIMER_DONE: return "POST_TIMER_DONE";
        case EVT_SUMMARY_TIMEOUT: return "SUMMARY_TIMEOUT";
        case EVT_CLI_LOGIN:       return "CLI_LOGIN";
        case EVT_CLI_LOGOUT:      return "CLI_LOGOUT";
        case EVT_STOP:            return "STOP";
        case EVT_FAULT:           return "FAULT";
        case EVT_RESET:           return "RESET";
        default:                  return "NONE";
    }
}
