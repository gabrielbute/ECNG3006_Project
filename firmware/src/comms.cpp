#include "comms.h"
#include "app_hooks.h"
#include "config.h"
#include "crc.h"
#include "alarm.h"
#include "storage.h"
#include <FreeRTOS_SAMD21.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static SemaphoreHandle_t serialMutex = nullptr;
static SemaphoreHandle_t cliSyncSem  = nullptr;

// Security / PIN state (Q4)
static bool     cliAuthenticated = false;
static uint32_t cliAuthExpiryMs  = 0;
static uint8_t  pinFailCount     = 0;
static uint32_t lockoutUntilMs   = 0;
static bool     simModeEnabled   = false;
static bool     rawCliEnabled    = false;

static constexpr uint32_t CLI_SESSION_TIMEOUT_MS = 300000UL; // 5 min inactivity
static constexpr uint32_t PIN_LOCKOUT_MS         = 60000UL;  // 60 s after 3 failures

// Dual independent line buffers for USB CDC (Serial) and CH340 UART (Serial1)
static char    usbLine[96];
static uint8_t usbPos = 0;
static char    uartLine[96];
static uint8_t uartPos = 0;

void commsInit(void)
{
    if (!serialMutex) serialMutex = xSemaphoreCreateMutex();
    if (!cliSyncSem)  cliSyncSem  = xSemaphoreCreateBinary();
}

void commsPrintLine(const char *line)
{
    if (!line) return;
    if (serialMutex && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        xSemaphoreTake(serialMutex, portMAX_DELAY);
        Serial.println(line);
        Serial1.println(line);
        xSemaphoreGive(serialMutex);
    } else {
        Serial.println(line);
        Serial1.println(line);
    }
}

void commsPrintf(const char *fmt, ...)
{
    char buf[192];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    commsPrintLine(buf);
}

void commsSendVitalsPacket(const VitalsSnapshot &v, const SystemConfig &cfg, const char *devUUID)
{
    char iso[24];
    formatIsoTimestamp(v.unix_time, iso, sizeof(iso));
    const char *pStr = (v.phase == PHASE_POST_MED) ? "PM" :
                       (v.phase == PHASE_EPISODE)  ? "EP" : "NONE";

    // Payload inside $...*CRC16
    char payload[128];
    snprintf(payload, sizeof(payload),
             "VIT,%s,%s,%u,%s,%s,%u,%u,%u,0x%02X",
             devUUID ? devUUID : "UNKNOWN",
             cfg.patient_id,
             (unsigned)v.seq,
             iso,
             pStr,
             (unsigned)v.hr_bpm,
             (unsigned)v.spo2_pct,
             (unsigned)v.rr_bpm,
             (unsigned)v.flags);

    uint16_t crc = crc16_ccitt((const uint8_t *)payload, strlen(payload));
    commsPrintf("$%s*%04X", payload, (unsigned)crc);
}

void commsSendRawSample(uint16_t ir, uint16_t red, uint32_t timestamp_ms)
{
    commsPrintf("$RAW,%lu,%u,%u", (unsigned long)timestamp_ms, (unsigned)ir, (unsigned)red);
}

bool commsIsAuthenticated(void)
{
    if (!cliAuthenticated) return false;
    if ((int32_t)(cliAuthExpiryMs - millis()) <= 0) {
        cliAuthenticated = false;
        if (fsmGetState() == STATE_SERVICE) {
            appPostEvent(EVT_CLI_LOGOUT);
        }
        return false;
    }
    return true;
}

bool commsIsSimEnabled(void)
{
    return simModeEnabled;
}

bool commsIsRawStreamEnabled(void)
{
    return rawCliEnabled || configDipRawStreamEnabled();
}

static bool requireAuth(void)
{
    if (commsIsAuthenticated()) {
        cliAuthExpiryMs = millis() + CLI_SESSION_TIMEOUT_MS;
        return true;
    }
    commsPrintLine("ERR: Authentication required. Use 'login <pin>' (default 1234).");
    return false;
}

static void saveConfigSync(void)
{
    LogRequest req;
    memset(&req, 0, sizeof(req));
    req.cmd = LOG_CMD_SAVE_CONFIG;
    req.done_sem = (void *)cliSyncSem;
    if (appEnqueueLogRequest(req, 200)) {
        xSemaphoreTake(cliSyncSem, pdMS_TO_TICKS(1500));
    }
}

static void handleCliCommand(char *cmdLine)
{
    // Trim leading/trailing whitespace
    while (*cmdLine == ' ' || *cmdLine == '\t') ++cmdLine;
    size_t len = strlen(cmdLine);
    while (len > 0 && (cmdLine[len - 1] == ' ' || cmdLine[len - 1] == '\t')) {
        cmdLine[--len] = '\0';
    }
    if (len == 0) return;

    // Tokenize up to 4 arguments
    char *argv[4] = {nullptr, nullptr, nullptr, nullptr};
    uint8_t argc = 0;
    char *tok = strtok(cmdLine, " ");
    while (tok && argc < 4) {
        argv[argc++] = tok;
        tok = strtok(nullptr, " ");
    }
    if (argc == 0) return;

    // --- Public commands (available before login) ---
    if (strcmp(argv[0], "help") == 0) {
        commsPrintLine("Commands:");
        commsPrintLine("  login <pin> | logout | status | start | ack | stop | reset");
        commsPrintLine("  list | dump <FILE> | last           (PIN required)");
        commsPrintLine("  set interval <1..60> | count <1..3600> | format <csv|bin|both|all>");
        commsPrintLine("  set postdelay <5..3600> | postdur <5..600> | cal <a> <b> | adcscale <f>");
        commsPrintLine("  set patient <ID> | pin <NEWPIN> | settime <unix_epoch>");
        commsPrintLine("  sim <on|off> | raw <on|off>         (bench testing & calibration)");
        return;
    }

    if (strcmp(argv[0], "login") == 0) {
        if (lockoutUntilMs > 0 && (int32_t)(lockoutUntilMs - millis()) > 0) {
            uint32_t rem = (lockoutUntilMs - millis()) / 1000UL;
            commsPrintf("ERR: Locked out. Try again in %lu s.", (unsigned long)rem);
            return;
        }
        if (argc < 2) {
            commsPrintLine("Usage: login <pin>");
            return;
        }
        SystemConfig cfg;
        configGetBase(&cfg);
        if (pinHash(argv[1]) == cfg.pin_hash) {
            cliAuthenticated = true;
            cliAuthExpiryMs  = millis() + CLI_SESSION_TIMEOUT_MS;
            pinFailCount     = 0;
            lockoutUntilMs   = 0;
            if (fsmGetState() == STATE_SLEEP) {
                appPostEvent(EVT_CLI_LOGIN);
            }
            commsPrintf("OK: Logged in (DEV=%s).", appGetDeviceUUID());
        } else {
            ++pinFailCount;
            if (pinFailCount >= 3) {
                lockoutUntilMs = millis() + PIN_LOCKOUT_MS;
                pinFailCount = 0;
                commsPrintLine("ERR: 3 failed attempts. Locked out for 60 s.");
            } else {
                commsPrintf("ERR: Invalid PIN (%u/3).", (unsigned)pinFailCount);
            }
        }
        return;
    }

    if (strcmp(argv[0], "logout") == 0) {
        cliAuthenticated = false;
        if (fsmGetState() == STATE_SERVICE) appPostEvent(EVT_CLI_LOGOUT);
        commsPrintLine("OK: Logged out.");
        return;
    }

    if (strcmp(argv[0], "status") == 0) {
        SystemConfig cfg;
        configGet(&cfg);
        uint32_t epRem = 0, pwRem = 0, pmRem = 0;
        appGetTimers(&epRem, &pwRem, &pmRem);
        char iso[24];
        formatIsoTimestamp(appGetUnixTime(), iso, sizeof(iso));
        commsPrintf("STATE=%s TIME=%s DEV=%s SD=%s AUTH=%s SIM=%s DIP=0x%X VBAT=%.2fV",
                    fsmStateName(fsmGetState()), iso, appGetDeviceUUID(),
                    storageIsReady() ? "OK" : "NO",
                    commsIsAuthenticated() ? "YES" : "NO",
                    simModeEnabled ? "ON" : "OFF",
                    (unsigned)configReadDipMask(),
                    (double)appReadBatteryVoltage());
        commsPrintf("CFG: int=%us max=%u fmt=%u ep=%us delay=%us pm=%us cal=(%.1f,%.1f) scale=%.1f",
                    (unsigned)cfg.log_interval_s, (unsigned)cfg.max_readings,
                    (unsigned)cfg.storage_format, (unsigned)cfg.episode_dur_s,
                    (unsigned)cfg.post_delay_s, (unsigned)cfg.post_dur_s,
                    (double)cfg.cal_a, (double)cfg.cal_b, (double)cfg.adc_scale);
        if (epRem > 0 || pwRem > 0 || pmRem > 0) {
            commsPrintf("TIMERS: ep=%lus post_wait=%lus post_med=%lus",
                        (unsigned long)epRem, (unsigned long)pwRem, (unsigned long)pmRem);
        }
        return;
    }

    if (strcmp(argv[0], "start") == 0) {
        appPostEvent(EVT_START_BTN);
        commsPrintLine("OK: START posted.");
        return;
    }
    if (strcmp(argv[0], "ack") == 0) {
        alarmSilence(60000UL);
        appPostEvent(EVT_ACK_BTN);
        commsPrintLine("OK: ACK posted (alarms silenced 60 s).");
        return;
    }
    if (strcmp(argv[0], "stop") == 0) {
        appPostEvent(EVT_STOP);
        commsPrintLine("OK: STOP posted.");
        return;
    }
    if (strcmp(argv[0], "reset") == 0) {
        appPostEvent(EVT_RESET);
        commsPrintLine("OK: RESET posted.");
        return;
    }

    if (strcmp(argv[0], "sim") == 0 && argc >= 2) {
        simModeEnabled = (strcmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0);
        commsPrintf("OK: Simulation mode %s.", simModeEnabled ? "ON" : "OFF");
        return;
    }
    if (strcmp(argv[0], "raw") == 0 && argc >= 2) {
        rawCliEnabled = (strcmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0);
        commsPrintf("OK: Raw stream %s.", rawCliEnabled ? "ON" : "OFF");
        return;
    }

    // --- Authenticated commands (Q4 / Q7 / Q8) ---
    if (!requireAuth()) return;

    if (strcmp(argv[0], "list") == 0) {
        LogRequest req;
        memset(&req, 0, sizeof(req));
        req.cmd = LOG_CMD_LIST_FILES;
        req.done_sem = (void *)cliSyncSem;
        if (appEnqueueLogRequest(req, 200)) {
            xSemaphoreTake(cliSyncSem, pdMS_TO_TICKS(3000));
        }
        return;
    }

    if (strcmp(argv[0], "dump") == 0) {
        if (argc < 2) {
            commsPrintLine("Usage: dump <FILENAME>");
            return;
        }
        LogRequest req;
        memset(&req, 0, sizeof(req));
        req.cmd = LOG_CMD_DUMP_FILE;
        strncpy(req.filename, argv[1], sizeof(req.filename) - 1);
        req.done_sem = (void *)cliSyncSem;
        if (appEnqueueLogRequest(req, 200)) {
            xSemaphoreTake(cliSyncSem, pdMS_TO_TICKS(10000));
        }
        return;
    }

    if (strcmp(argv[0], "last") == 0) {
        LogRequest req;
        memset(&req, 0, sizeof(req));
        req.cmd = LOG_CMD_LAST_SUMMARY;
        req.done_sem = (void *)cliSyncSem;
        if (appEnqueueLogRequest(req, 200)) {
            xSemaphoreTake(cliSyncSem, pdMS_TO_TICKS(2000));
        }
        return;
    }

    if (strcmp(argv[0], "settime") == 0 && argc >= 2) {
        uint32_t ep = (uint32_t)strtoul(argv[1], nullptr, 10);
        appSetUnixTime(ep);
        char iso[24];
        formatIsoTimestamp(ep, iso, sizeof(iso));
        commsPrintf("OK: RTC updated to %s", iso);
        return;
    }

    if (strcmp(argv[0], "set") == 0 && argc >= 3) {
        SystemConfig cfg;
        configGetBase(&cfg);
        bool updated = false;

        if (strcmp(argv[1], "interval") == 0) {
            long val = strtol(argv[2], nullptr, 10);
            if (val >= 1 && val <= 60) { cfg.log_interval_s = (uint16_t)val; updated = true; }
        } else if (strcmp(argv[1], "count") == 0) {
            long val = strtol(argv[2], nullptr, 10);
            if (val >= 1 && val <= 3600) { cfg.max_readings = (uint16_t)val; updated = true; }
        } else if (strcmp(argv[1], "format") == 0) {
            if (strcmp(argv[2], "csv") == 0)       { cfg.storage_format = FMT_CSV;  updated = true; }
            else if (strcmp(argv[2], "bin") == 0)  { cfg.storage_format = FMT_BIN;  updated = true; }
            else if (strcmp(argv[2], "both") == 0) { cfg.storage_format = FMT_BOTH; updated = true; }
            else if (strcmp(argv[2], "all") == 0)  { cfg.storage_format = FMT_ALL;  updated = true; }
        } else if (strcmp(argv[1], "postdelay") == 0) {
            long val = strtol(argv[2], nullptr, 10);
            if (val >= 5 && val <= 3600) { cfg.post_delay_s = (uint16_t)val; updated = true; }
        } else if (strcmp(argv[1], "postdur") == 0) {
            long val = strtol(argv[2], nullptr, 10);
            if (val >= 5 && val <= 600) { cfg.post_dur_s = (uint16_t)val; updated = true; }
        } else if (strcmp(argv[1], "cal") == 0 && argc >= 4) {
            cfg.cal_a = strtof(argv[2], nullptr);
            cfg.cal_b = strtof(argv[3], nullptr);
            updated = true;
        } else if (strcmp(argv[1], "adcscale") == 0) {
            float s = strtof(argv[2], nullptr);
            if (s >= 0.5f && s <= 10.0f) { cfg.adc_scale = s; updated = true; }
        } else if (strcmp(argv[1], "patient") == 0) {
            memset(cfg.patient_id, 0, sizeof(cfg.patient_id));
            strncpy(cfg.patient_id, argv[2], sizeof(cfg.patient_id) - 1);
            updated = true;
        } else if (strcmp(argv[1], "pin") == 0) {
            if (strlen(argv[2]) >= 4) {
                cfg.pin_hash = pinHash(argv[2]);
                updated = true;
            }
        }

        if (updated && configSet(&cfg)) {
            saveConfigSync();
            commsPrintLine("OK: Configuration updated and saved to SD A/B slot.");
        } else {
            commsPrintLine("ERR: Invalid parameter or range.");
        }
        return;
    }

    commsPrintf("ERR: Unknown command '%s'. Type 'help'.", argv[0]);
}

static void feedSerialStream(Stream &s, char *buf, uint8_t &pos, size_t maxLen)
{
    while (s.available() > 0) {
        char c = (char)s.read();
        if (c == '\r') continue;
        if (c == '\n') {
            buf[pos] = '\0';
            pos = 0;
            handleCliCommand(buf);
        } else if (pos < maxLen - 1) {
            buf[pos++] = c;
        }
    }
}

void commsPollCli(void)
{
    feedSerialStream(Serial,  usbLine,  usbPos,  sizeof(usbLine));
    feedSerialStream(Serial1, uartLine, uartPos, sizeof(uartLine));
}
