/*
 * ECNG 3006 Group Project — Firmware
 * Board:     Arduino MKR Zero (ATSAMD21G18A, 48 MHz, 3.3 V)
 * Framework: Arduino + FreeRTOS (FreeRTOS_SAMD21)
 * Scenario:  Home pulse-oximetry monitor for wheezy pre-school children
 *            (30 s episode reading + 10 min post-medication follow-up)
 */

#include <Arduino.h>
#include <FreeRTOS_SAMD21.h>
#include <RTCZero.h>
#include <stdio.h>
#include <string.h>

#include "pins.h"
#include "types.h"
#include "crc.h"
#include "config.h"
#include "fsm.h"
#include "dsp.h"
#include "alarm.h"
#include "storage.h"
#include "comms.h"
#include "app_hooks.h"

// ----------------------------------------------------------------------------
// Global Kernel Objects & Hardware Handles
// ----------------------------------------------------------------------------
static RTCZero rtc;
static char devUuidShort[12] = "00000000";

static QueueHandle_t     eventQueue    = nullptr;
static QueueHandle_t     vitalsMailbox = nullptr; // 1-slot xQueueOverwrite
static QueueHandle_t     logQueue      = nullptr;
static SemaphoreHandle_t dspSem        = nullptr;

// Lock-free Single-Producer Single-Consumer (AcqTask -> DspTask) 100 Hz ring
static constexpr uint8_t PPG_RING_LEN = 64;
static volatile PpgSample ppgRing[PPG_RING_LEN];
static volatile uint8_t   ppgHead = 0;
static volatile uint8_t   ppgTail = 0;

// Active session / timer tracking (owned by FsmTask / DspTask)
static volatile uint16_t     activeSessionId  = 0;
static volatile SessionPhase activePhase      = PHASE_NONE;
static volatile uint32_t     phaseElapsedMs   = 0;
static volatile uint16_t     phaseLoggedCount = 0;
static volatile bool         fingerPaused     = false;
static volatile uint32_t     postWaitTargetEp = 0;
static volatile uint32_t     summaryStartMs   = 0;
static volatile AlarmLevel   currentAlarmLvl  = ALARM_NONE;

// Button ISR debounce timestamps
static volatile uint32_t lastStartIsrMs = 0;
static volatile uint32_t lastAckIsrMs   = 0;

// ----------------------------------------------------------------------------
// App Hooks (shared across comms / storage)
// ----------------------------------------------------------------------------
bool appPostEvent(SystemEvent evt)
{
    if (!eventQueue) return false;
    return xQueueSend(eventQueue, &evt, 0) == pdPASS;
}

bool appEnqueueLogRequest(const LogRequest &req, uint32_t waitMs)
{
    if (!logQueue) return false;
    return xQueueSend(logQueue, &req, pdMS_TO_TICKS(waitMs)) == pdPASS;
}

uint32_t appGetUnixTime(void)
{
    return rtc.getEpoch();
}

void appSetUnixTime(uint32_t epoch)
{
    rtc.setEpoch(epoch);
}

const char *appGetDeviceUUID(void)
{
    return devUuidShort;
}

float appReadBatteryVoltage(void)
{
    // MKR Zero internal battery divider: 12-bit ADC against 3.3 V reference
    uint32_t sum = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        sum += (uint32_t)analogRead(ADC_BATTERY);
    }
    float raw = (float)sum * 0.25f;
    // Standard MKR Zero resistor divider scales ~4.2 V LiPo into 3.3 V ADC range (factor ~1.27 -> 4.3V FS)
    return raw * (4.3f / (float)ADC_MAX);
}

void appGetTimers(uint32_t *epRemS, uint32_t *postWaitRemS, uint32_t *pmRemS)
{
    SystemConfig cfg;
    configGet(&cfg);
    SystemState st = fsmGetState();

    uint32_t ep = 0, pw = 0, pm = 0;
    if (st == STATE_MEASURE_EP) {
        uint32_t elapS = phaseElapsedMs / 1000UL;
        ep = (elapS < cfg.episode_dur_s) ? (cfg.episode_dur_s - elapS) : 0;
    } else if (st == STATE_POST_WAIT && postWaitTargetEp > 0) {
        uint32_t now = rtc.getEpoch();
        pw = (now < postWaitTargetEp) ? (postWaitTargetEp - now) : 0;
    } else if (st == STATE_MEASURE_PM) {
        uint32_t elapS = phaseElapsedMs / 1000UL;
        pm = (elapS < cfg.post_dur_s) ? (cfg.post_dur_s - elapS) : 0;
    }
    if (epRemS)       *epRemS = ep;
    if (postWaitRemS) *postWaitRemS = pw;
    if (pmRemS)       *pmRemS = pm;
}

// ----------------------------------------------------------------------------
// External Interrupt Handlers (D0 = START, D1 = ACK)
// ----------------------------------------------------------------------------
static void isrBtnStart(void)
{
    uint32_t now = millis();
    if ((now - lastStartIsrMs) < 50UL) return;
    lastStartIsrMs = now;

    BaseType_t woken = pdFALSE;
    SystemEvent evt = EVT_START_BTN;
    xQueueSendFromISR(eventQueue, &evt, &woken);
    portYIELD_FROM_ISR(woken);
}

static void isrBtnAck(void)
{
    uint32_t now = millis();
    if ((now - lastAckIsrMs) < 50UL) return;
    lastAckIsrMs = now;

    BaseType_t woken = pdFALSE;
    SystemEvent evt = EVT_ACK_BTN;
    xQueueSendFromISR(eventQueue, &evt, &woken);
    portYIELD_FROM_ISR(woken);
}

// ----------------------------------------------------------------------------
// Task 1: Acquisition Task (100 Hz periodic, Priority 4 - Highest)
// ----------------------------------------------------------------------------
static void acqTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t lastWake = xTaskGetTickCount();
    uint8_t batchCount = 0;

    for (;;) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PPG_SAMPLE_MS));

        SystemState st = fsmGetState();
        bool needSample = (st == STATE_CHECK || fsmIsMeasuring(st) ||
                           commsIsRawStreamEnabled());
        if (!needSample) {
            batchCount = 0;
            continue;
        }

        uint32_t nowMs = millis();
        uint16_t irVal = 0, redVal = 0;

        if (commsIsSimEnabled()) {
            dspGenerateSimSample(&irVal, &redVal, nowMs);
        } else {
            // 4x oversampling on each ADC channel to reduce switching noise
            uint32_t irAcc = 0, redAcc = 0;
            for (uint8_t i = 0; i < 4; ++i) {
                irAcc  += (uint32_t)analogRead(PIN_PPG_IR);
                redAcc += (uint32_t)analogRead(PIN_PPG_RED);
            }
            irVal  = (uint16_t)(irAcc  >> 2);
            redVal = (uint16_t)(redAcc >> 2);
        }

        // Push into SPSC ring buffer
        uint8_t nextHead = (ppgHead + 1) % PPG_RING_LEN;
        if (nextHead != ppgTail) {
            ppgRing[ppgHead].ir           = irVal;
            ppgRing[ppgHead].red          = redVal;
            ppgRing[ppgHead].timestamp_ms = nowMs;
            ppgHead = nextHead;
        }

        if (commsIsRawStreamEnabled()) {
            commsSendRawSample(irVal, redVal, nowMs);
        }

        // Wake DspTask every 10 samples (100 ms)
        ++batchCount;
        if (batchCount >= 10) {
            batchCount = 0;
            xSemaphoreGive(dspSem);
        }
    }
}

// ----------------------------------------------------------------------------
// Task 2: DSP Task (100 ms filter feed / 1 s vitals output, Priority 3)
// ----------------------------------------------------------------------------
static void dspTask(void *pvParameters)
{
    (void)pvParameters;
    uint16_t secSampleCnt = 0;
    uint16_t seqCounter   = 0;
    uint16_t logTickCnt   = 0;
    uint8_t  checkGoodCnt = 0;

    for (;;) {
        if (xSemaphoreTake(dspSem, pdMS_TO_TICKS(250)) == pdPASS) {
            SystemState st = fsmGetState();

            // Drain SPSC ring buffer
            while (ppgTail != ppgHead) {
                uint16_t ir  = ppgRing[ppgTail].ir;
                uint16_t red = ppgRing[ppgTail].red;
                uint32_t ts  = ppgRing[ppgTail].timestamp_ms;
                ppgTail = (ppgTail + 1) % PPG_RING_LEN;

                dspPushSample(ir, red, ts);
                ++secSampleCnt;
            }

            if (st == STATE_CHECK) {
                if (dspIsFingerDetected() || commsIsSimEnabled()) {
                    ++checkGoodCnt;
                    if (checkGoodCnt >= 5) { // ~0.5 s stable finger
                        checkGoodCnt = 0;
                        appPostEvent(EVT_CHECK_OK);
                    }
                } else {
                    checkGoodCnt = 0;
                }
            } else {
                checkGoodCnt = 0;
            }

            // Compute HR / SpO2 / RR once per 100 samples (1.0 s)
            if (secSampleCnt >= PPG_SAMPLE_HZ) {
                secSampleCnt = 0;

                if (!fsmIsMeasuring(st)) {
                    currentAlarmLvl = ALARM_NONE;
                    continue;
                }

                SystemConfig cfg;
                configGet(&cfg);

                VitalsSnapshot snap;
                dspComputeVitals(cfg, &snap);
                snap.unix_time = rtc.getEpoch();
                snap.seq       = ++seqCounter;
                snap.phase     = (uint8_t)activePhase;
                snap.vbat      = appReadBatteryVoltage();
                if (snap.vbat < 3.45f) snap.flags |= FLAG_LOW_BAT;
                if (commsIsSimEnabled()) snap.flags |= FLAG_SIM_MODE;

                AlarmLevel lvl = alarmEvaluate(&snap, cfg);
                currentAlarmLvl = lvl;

                // Publish latest vitals to mailbox
                xQueueOverwrite(vitalsMailbox, &snap);

                // Live verifiable telemetry packet (Q4)
                commsSendVitalsPacket(snap, cfg, devUuidShort);

                if (snap.valid) {
                    fingerPaused = false;
                    ++logTickCnt;
                    if (logTickCnt >= cfg.log_interval_s) {
                        logTickCnt = 0;
                        LogRequest req;
                        memset(&req, 0, sizeof(req));
                        req.cmd    = LOG_CMD_RECORD;
                        req.vitals = snap;
                        if (appEnqueueLogRequest(req, 0)) {
                            ++phaseLoggedCount;
                        }
                    }
                } else {
                    // Pause 30 s measurement timer while finger is off
                    fingerPaused = true;
                }
            }
        }
    }
}

// ----------------------------------------------------------------------------
// Task 3: Session FSM & Timer Supervisor Task (Priority 3)
// ----------------------------------------------------------------------------
static void fsmTask(void *pvParameters)
{
    (void)pvParameters;
    uint32_t lastTickMs = millis();

    for (;;) {
        SystemEvent evt = EVT_NONE;
        if (xQueueReceive(eventQueue, &evt, pdMS_TO_TICKS(200)) == pdPASS) {
            if (evt == EVT_ACK_BTN) {
                alarmSilence(60000UL);
            }

            SystemState prev = fsmGetState();
            SystemState next = fsmHandleEvent(evt);

            if (next != prev) {
                commsPrintf("[FSM] %s: %s -> %s",
                            fsmEventName(evt), fsmStateName(prev), fsmStateName(next));

                // Exit actions for previous state
                if (fsmIsMeasuring(prev)) {
                    LogRequest endReq;
                    memset(&endReq, 0, sizeof(endReq));
                    endReq.cmd = LOG_CMD_END_SESSION;
                    appEnqueueLogRequest(endReq, 100);
                    currentAlarmLvl = ALARM_NONE;
                }

                // Entry actions for new state
                if (next == STATE_CHECK) {
                    if (!storageIsReady()) {
                        commsPrintLine("WARN: SD not ready; logging disabled.");
                    }
                    dspReset();
                    alarmClearSilence();
                    activeSessionId = storageAllocSessionId();
                    commsPrintf("Place finger on sensor (Session S%04u)...",
                                (unsigned)activeSessionId);
                } else if (next == STATE_MEASURE_EP) {
                    activePhase      = PHASE_EPISODE;
                    phaseElapsedMs   = 0;
                    phaseLoggedCount = 0;
                    fingerPaused     = false;

                    LogRequest startReq;
                    memset(&startReq, 0, sizeof(startReq));
                    startReq.cmd        = LOG_CMD_START_SESSION;
                    startReq.session_id = activeSessionId;
                    startReq.phase      = PHASE_EPISODE;
                    appEnqueueLogRequest(startReq, 100);
                } else if (next == STATE_AWAIT_MEDS) {
                    commsPrintLine("Episode complete. Administer reliever meds and press ACK.");
                    alarmTriggerReminderBeep();
                } else if (next == STATE_POST_WAIT) {
                    SystemConfig cfg;
                    configGet(&cfg);
                    postWaitTargetEp = rtc.getEpoch() + cfg.post_delay_s;
                    commsPrintf("Post-medication timer started (%u s).",
                                (unsigned)cfg.post_delay_s);
                } else if (next == STATE_MEASURE_PM) {
                    dspReset();
                    alarmClearSilence();
                    activePhase      = PHASE_POST_MED;
                    phaseElapsedMs   = 0;
                    phaseLoggedCount = 0;
                    fingerPaused     = false;

                    LogRequest startReq;
                    memset(&startReq, 0, sizeof(startReq));
                    startReq.cmd        = LOG_CMD_START_SESSION;
                    startReq.session_id = activeSessionId;
                    startReq.phase      = PHASE_POST_MED;
                    appEnqueueLogRequest(startReq, 100);
                } else if (next == STATE_SUMMARY) {
                    summaryStartMs = millis();
                    LogRequest sumReq;
                    memset(&sumReq, 0, sizeof(sumReq));
                    sumReq.cmd = LOG_CMD_LAST_SUMMARY;
                    appEnqueueLogRequest(sumReq, 100);
                } else if (next == STATE_SLEEP) {
                    activePhase      = PHASE_NONE;
                    postWaitTargetEp = 0;
                    currentAlarmLvl  = ALARM_NONE;
                }
            }
        }

        // Periodic timer supervision (every ~200 ms)
        uint32_t nowMs = millis();
        uint32_t dtMs  = nowMs - lastTickMs;
        lastTickMs     = nowMs;

        SystemState st = fsmGetState();
        SystemConfig cfg;
        configGet(&cfg);

        if (st == STATE_MEASURE_EP) {
            if (!fingerPaused) phaseElapsedMs += dtMs;
            if (phaseElapsedMs >= (uint32_t)cfg.episode_dur_s * 1000UL ||
                phaseLoggedCount >= cfg.max_readings) {
                appPostEvent(EVT_PHASE_DONE);
            }
        } else if (st == STATE_MEASURE_PM) {
            if (!fingerPaused) phaseElapsedMs += dtMs;
            if (phaseElapsedMs >= (uint32_t)cfg.post_dur_s * 1000UL ||
                phaseLoggedCount >= cfg.max_readings) {
                appPostEvent(EVT_PHASE_DONE);
            }
        } else if (st == STATE_POST_WAIT && postWaitTargetEp > 0) {
            if (rtc.getEpoch() >= postWaitTargetEp) {
                postWaitTargetEp = 0;
                alarmTriggerReminderBeep();
                commsPrintLine("10-min post-medication wait complete! Starting post-med check.");
                appPostEvent(EVT_POST_TIMER_DONE);
            }
        } else if (st == STATE_SUMMARY) {
            if ((nowMs - summaryStartMs) >= 60000UL) {
                appPostEvent(EVT_SUMMARY_TIMEOUT);
            }
        }
    }
}

// ----------------------------------------------------------------------------
// Task 4: Alarm & UI Outputs Task (100 ms, Priority 3)
// ----------------------------------------------------------------------------
static void alarmTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t lastWake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(100));
        alarmUpdateOutputs(fsmGetState(), currentAlarmLvl);
    }
}

// ----------------------------------------------------------------------------
// Task 5: Logger Task — Sole Owner of SD Card / SPI1 (Priority 2)
// ----------------------------------------------------------------------------
static void logTask(void *pvParameters)
{
    (void)pvParameters;
    LogRequest req;

    for (;;) {
        if (xQueueReceive(logQueue, &req, portMAX_DELAY) == pdPASS) {
            storageHandleRequest(req, devUuidShort);
        }
    }
}

// ----------------------------------------------------------------------------
// Task 6: Communications & Secured CLI Task (Priority 2)
// ----------------------------------------------------------------------------
static void comTask(void *pvParameters)
{
    (void)pvParameters;

    for (;;) {
        commsPollCli();
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// ----------------------------------------------------------------------------
// Setup & Idle Loop
// ----------------------------------------------------------------------------
void setup()
{
    analogReadResolution(ADC_BITS);

    Serial.begin(115200);
    Serial1.begin(115200);
    unsigned long waitStart = millis();
    while (!Serial && (millis() - waitStart) < 2000UL) { }

    // Configure GPIO pins (verified vs esp32.co.uk/arduino-mkr-zero-pinout/)
    pinMode(PIN_BTN_START, INPUT_PULLUP);
    pinMode(PIN_BTN_ACK,   INPUT_PULLUP);
    pinMode(PIN_DIP_0,     INPUT_PULLUP);
    pinMode(PIN_DIP_1,     INPUT_PULLUP);
    pinMode(PIN_DIP_2,     INPUT_PULLUP);
    pinMode(PIN_DIP_3,     INPUT_PULLUP);
    pinMode(PIN_AFE_EN,    OUTPUT);
    digitalWrite(PIN_AFE_EN, LOW);

    // Initialize internal 32.768 kHz RTC
    rtc.begin();
    if (rtc.getYear() < 26) {
        rtc.setTime(0, 0, 0);
        rtc.setDate(30, 11, 26);
    }

    // Read SAMD21 128-bit hardware serial ID (Q4 traceability)
    char fullUuid[36] = {0};
    getDeviceUUID(devUuidShort, sizeof(devUuidShort), fullUuid, sizeof(fullUuid));

    // Initialize modules
    configInit();
    dspInit();
    alarmInit();
    fsmInit();
    commsInit();

    SystemConfig sdCfg;
    configGetBase(&sdCfg);
    bool restored = false;
    bool sdOk = storageInit(&sdCfg, &restored);
    if (sdOk && restored) {
        configSet(&sdCfg);
    }

    commsPrintLine("=============================================================");
    commsPrintLine("ECNG 3006 Pulse-Oximetry Monitor (MKR Zero + FreeRTOS)");
    commsPrintf("FW=%s  DEV=%s  UUID=%s", FW_VERSION, devUuidShort, fullUuid);
    commsPrintf("SD=%s  CFG_RESTORED=%s  RCAUSE=0x%02X  DIP=0x%X",
                sdOk ? "OK" : "FAIL",
                restored ? "YES" : "NO",
                (unsigned)PM->RCAUSE.reg,
                (unsigned)configReadDipMask());
    commsPrintLine("Type 'help' or press START (D0). Default PIN: 1234.");
    commsPrintLine("=============================================================");

    // Create FreeRTOS synchronization primitives
    eventQueue    = xQueueCreate(12, sizeof(SystemEvent));
    vitalsMailbox = xQueueCreate(1,  sizeof(VitalsSnapshot));
    logQueue      = xQueueCreate(8,  sizeof(LogRequest));
    dspSem        = xSemaphoreCreateBinary();

    // Attach hardware interrupts for buttons
    attachInterrupt(digitalPinToInterrupt(PIN_BTN_START), isrBtnStart, FALLING);
    attachInterrupt(digitalPinToInterrupt(PIN_BTN_ACK),   isrBtnAck,   FALLING);

    // Spawn 6 rate-monotonic FreeRTOS tasks (priorities 1..4 within configMAX_PRIORITIES=5)
    xTaskCreate(acqTask,   "Acq",   192, nullptr, tskIDLE_PRIORITY + 4, nullptr);
    xTaskCreate(dspTask,   "DSP",   320, nullptr, tskIDLE_PRIORITY + 3, nullptr);
    xTaskCreate(fsmTask,   "FSM",   256, nullptr, tskIDLE_PRIORITY + 3, nullptr);
    xTaskCreate(alarmTask, "Alarm", 192, nullptr, tskIDLE_PRIORITY + 3, nullptr);
    xTaskCreate(logTask,   "Log",   512, nullptr, tskIDLE_PRIORITY + 2, nullptr);
    xTaskCreate(comTask,   "Com",   384, nullptr, tskIDLE_PRIORITY + 2, nullptr);

    vTaskStartScheduler();

    commsPrintLine("FATAL: FreeRTOS scheduler failed to start (insufficient heap)!");
    for (;;) { }
}

void loop()
{
    // Idle task: sleep CPU between FreeRTOS ticks & interrupts to save power (Q6)
    __WFI();
}
