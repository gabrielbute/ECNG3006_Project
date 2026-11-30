#include "alarm.h"
#include "pins.h"

static uint32_t silencedUntilMs  = 0;
static uint8_t  reminderSteps    = 0;
static uint16_t tickCounter      = 0;

void alarmInit(void)
{
    pinMode(PIN_BUZZER, OUTPUT);
    pinMode(PIN_LED_GREEN, OUTPUT);
    pinMode(PIN_LED_YELLOW, OUTPUT);
    pinMode(PIN_LED_RED, OUTPUT);
    pinMode(LED_BUILTIN, OUTPUT);

    noTone(PIN_BUZZER);
    digitalWrite(PIN_LED_GREEN, LOW);
    digitalWrite(PIN_LED_YELLOW, LOW);
    digitalWrite(PIN_LED_RED, LOW);
    digitalWrite(LED_BUILTIN, LOW);
}

AlarmLevel alarmEvaluate(VitalsSnapshot *v, const SystemConfig &cfg)
{
    if (!v) return ALARM_NONE;

    if (!v->valid || (v->flags & FLAG_FINGER_OFF)) {
        return ALARM_SIGNAL;
    }

    AlarmLevel lvl = ALARM_NONE;

    // Guard-banded thresholds (Q5): trigger at clinical limit +/- sensor error
    uint16_t spo2UrgentTrig    = (uint16_t)cfg.spo2_urgent_lim  + cfg.spo2_err_pct;
    uint16_t spo2CautionTrig   = (uint16_t)cfg.spo2_caution_lim + cfg.spo2_err_pct;
    int16_t  hrHighUrgentTrig  = (int16_t)cfg.hr_high_urgent_lim  - cfg.hr_err_bpm;
    int16_t  hrHighCautionTrig = (int16_t)cfg.hr_high_caution_lim - cfg.hr_err_bpm;
    uint16_t hrLowUrgentTrig   = (uint16_t)cfg.hr_low_urgent_lim   + cfg.hr_err_bpm;

    if (v->spo2_pct <= spo2UrgentTrig) {
        v->flags |= FLAG_SPO2_URGENT;
        lvl = ALARM_URGENT;
    } else if (v->spo2_pct <= spo2CautionTrig) {
        v->flags |= FLAG_SPO2_CAUTION;
        if (lvl < ALARM_CAUTION) lvl = ALARM_CAUTION;
    }

    if (v->hr_bpm >= hrHighUrgentTrig) {
        v->flags |= FLAG_HR_HIGH_URGENT;
        lvl = ALARM_URGENT;
    } else if (v->hr_bpm >= hrHighCautionTrig) {
        v->flags |= FLAG_HR_HIGH_CAUTION;
        if (lvl < ALARM_CAUTION) lvl = ALARM_CAUTION;
    }

    if (v->hr_bpm <= hrLowUrgentTrig) {
        v->flags |= FLAG_HR_LOW_URGENT;
        lvl = ALARM_URGENT;
    }

    return lvl;
}

void alarmSilence(uint32_t duration_ms)
{
    silencedUntilMs = millis() + duration_ms;
    noTone(PIN_BUZZER);
}

void alarmClearSilence(void)
{
    silencedUntilMs = 0;
}

bool alarmIsSilenced(void)
{
    if (silencedUntilMs == 0) return false;
    return (int32_t)(silencedUntilMs - millis()) > 0;
}

void alarmTriggerReminderBeep(void)
{
    reminderSteps = 6; // 600 ms double-chirp pattern at 100 ms tick
}

void alarmUpdateOutputs(SystemState st, AlarmLevel lvl)
{
    ++tickCounter;
    bool muted = alarmIsSilenced();

    // --- 1. LED_BUILTIN FreeRTOS Heartbeat ---
    uint8_t hbDiv = 10; // 1.0 s default
    if (st == STATE_MEASURE_EP || st == STATE_MEASURE_PM) hbDiv = 2;
    else if (st == STATE_ERROR) hbDiv = 1;
    else if (st == STATE_POST_WAIT) hbDiv = 15;
    if ((tickCounter % hbDiv) == 0) {
        digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    }

    // --- 2. Green / Yellow / Red Status LEDs ---
    bool gOn = false, yOn = false, rOn = false;
    switch (st) {
        case STATE_SLEEP:
            gOn = ((tickCounter % 30) == 0); // Brief 100 ms standby blink every 3 s
            break;
        case STATE_CHECK:
            gOn = ((tickCounter % 4) < 2);
            yOn = true;
            break;
        case STATE_MEASURE_EP:
        case STATE_MEASURE_PM:
            gOn = true;
            if (lvl == ALARM_URGENT)      rOn = ((tickCounter % 2) == 0);
            else if (lvl == ALARM_CAUTION) yOn = ((tickCounter % 4) < 2);
            else if (lvl == ALARM_SIGNAL)  yOn = ((tickCounter % 6) < 1);
            break;
        case STATE_AWAIT_MEDS:
            yOn = ((tickCounter % 6) < 3);
            break;
        case STATE_POST_WAIT:
            yOn = ((tickCounter % 20) < 2); // Low-power slow pulse
            break;
        case STATE_SUMMARY:
            gOn = true;
            yOn = true;
            break;
        case STATE_SERVICE:
            gOn = ((tickCounter % 10) < 5);
            break;
        case STATE_ERROR:
            rOn = ((tickCounter % 2) == 0);
            break;
        default:
            break;
    }

    digitalWrite(PIN_LED_GREEN,  gOn ? HIGH : LOW);
    digitalWrite(PIN_LED_YELLOW, yOn ? HIGH : LOW);
    digitalWrite(PIN_LED_RED,    rOn ? HIGH : LOW);

    // --- 3. PT-2040PO Piezo Buzzer Patterns (IEC 60601-1-8 inspired) ---
    if (reminderSteps > 0) {
        --reminderSteps;
        if (reminderSteps == 5 || reminderSteps == 2) {
            tone(PIN_BUZZER, 2400);
        } else {
            noTone(PIN_BUZZER);
        }
        return;
    }

    if (st == STATE_ERROR) {
        if ((tickCounter % 10) < 3) tone(PIN_BUZZER, 3500);
        else noTone(PIN_BUZZER);
        return;
    }

    if (!fsmIsMeasuring(st) || muted) {
        noTone(PIN_BUZZER);
        return;
    }

    uint8_t phase10 = tickCounter % 10; // 1.0 s cycle
    switch (lvl) {
        case ALARM_URGENT:
            // High priority: rapid 3-burst @ 4000 Hz (PT-2040PO resonant peak)
            if (phase10 == 0 || phase10 == 2 || phase10 == 4) tone(PIN_BUZZER, 4000);
            else noTone(PIN_BUZZER);
            break;
        case ALARM_CAUTION:
            // Medium priority: 2-burst @ 2800 Hz every 2 s
            if ((tickCounter % 20) == 0 || (tickCounter % 20) == 3) tone(PIN_BUZZER, 2800);
            else noTone(PIN_BUZZER);
            break;
        case ALARM_SIGNAL:
            // Technical alert: brief chirp @ 1200 Hz every 3 s
            if ((tickCounter % 30) == 0) tone(PIN_BUZZER, 1200);
            else noTone(PIN_BUZZER);
            break;
        default:
            noTone(PIN_BUZZER);
            break;
    }
}
