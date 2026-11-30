#include "storage.h"
#include "config.h"
#include "comms.h"
#include "crc.h"
#include <FreeRTOS_SAMD21.h>
#include <SPI.h>
#include <SD.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool     sdReady       = false;
static uint16_t nextSessionId = 1;
static uint16_t lastSessionId = 0;
static uint8_t  nextCfgSlot   = 0; // 0 = CFG_A.BIN, 1 = CFG_B.BIN

static File csvFile;
static File binFile;
static File jslFile;
static bool csvOpen = false;
static bool binOpen = false;
static bool jslOpen = false;

static SessionSummary currentSummary;
static SessionPhase   activePhase = PHASE_NONE;
static uint16_t       activeSid   = 0;

// Track stats accumulators for Episode vs Post-Medication comparison
struct PhaseAccum {
    uint32_t hrSum;
    uint32_t spo2Sum;
    uint32_t rrSum;
    uint16_t rrCount;
    uint8_t  minSpo2;
    uint16_t count;
};
static PhaseAccum epAccum;
static PhaseAccum pmAccum;

static void resetPhaseAccum(PhaseAccum *a)
{
    memset(a, 0, sizeof(PhaseAccum));
    a->minSpo2 = 100;
}

static void updatePhaseAccum(PhaseAccum *a, const VitalsSnapshot &v)
{
    if (!v.valid) return;
    a->hrSum   += v.hr_bpm;
    a->spo2Sum += v.spo2_pct;
    if (v.spo2_pct < a->minSpo2) a->minSpo2 = v.spo2_pct;
    if (v.rr_bpm > 0) {
        a->rrSum += v.rr_bpm;
        ++a->rrCount;
    }
    ++a->count;
}

static PhaseStats finalizeAccum(const PhaseAccum &a)
{
    PhaseStats s;
    memset(&s, 0, sizeof(PhaseStats));
    s.count = a.count;
    if (a.count > 0) {
        s.mean_hr   = (float)a.hrSum / (float)a.count;
        s.mean_spo2 = (float)a.spo2Sum / (float)a.count;
        s.min_spo2  = a.minSpo2;
    }
    if (a.rrCount > 0) {
        s.mean_rr = (float)a.rrSum / (float)a.rrCount;
    }
    return s;
}

static void buildFilename(char *out, size_t len, uint16_t sid,
                          SessionPhase phase, const char *ext)
{
    const char *pTag = (phase == PHASE_POST_MED) ? "PM" : "EP";
    snprintf(out, len, "S%04u_%s.%s", (unsigned)sid, pTag, ext);
}

static bool verifyBinFile(const char *fname, uint32_t *validCount, bool repair)
{
    File f = SD.open(fname, FILE_READ);
    if (!f) return false;

    uint32_t fSize = f.size();
    uint32_t recSize = sizeof(LogRecord);
    uint32_t fullRecs = fSize / recSize;
    uint32_t validRecs = 0;

    LogRecord rec;
    for (uint32_t i = 0; i < fullRecs; ++i) {
        if (f.read((uint8_t *)&rec, recSize) != (int)recSize) break;
        if (rec.magic != LOG_RECORD_MAGIC) break;
        uint32_t calc = crc32_calc((const uint8_t *)&rec, recSize - sizeof(uint32_t));
        if (calc != rec.crc32) break;
        ++validRecs;
    }
    f.close();

    if (validCount) *validCount = validRecs;

    uint32_t validBytes = validRecs * recSize;
    if (repair && validBytes < fSize) {
        // Power-loss recovery: rewrite only CRC-verified records via temp file
        File src = SD.open(fname, FILE_READ);
        SD.remove("RECOV.TMP");
        File tmp = SD.open("RECOV.TMP", FILE_WRITE);
        if (src && tmp) {
            for (uint32_t i = 0; i < validRecs; ++i) {
                src.read((uint8_t *)&rec, recSize);
                tmp.write((const uint8_t *)&rec, recSize);
            }
            tmp.flush();
        }
        if (src) src.close();
        if (tmp) tmp.close();

        SD.remove(fname);
        File rSrc = SD.open("RECOV.TMP", FILE_READ);
        File dst  = SD.open(fname, FILE_WRITE);
        if (rSrc && dst) {
            while (rSrc.read((uint8_t *)&rec, recSize) == (int)recSize) {
                dst.write((const uint8_t *)&rec, recSize);
            }
            dst.flush();
        }
        if (rSrc) rSrc.close();
        if (dst)  dst.close();
        SD.remove("RECOV.TMP");
        return true;
    }
    return (validBytes == fSize);
}

static void scanDirectoryForSessions(char *latestBinOut, size_t len)
{
    uint16_t maxSid = 0;
    if (latestBinOut && len > 0) latestBinOut[0] = '\0';

    File root = SD.open("/");
    if (!root) return;

    while (true) {
        File entry = root.openNextFile();
        if (!entry) break;
        if (!entry.isDirectory()) {
            const char *name = entry.name();
            // Match Sxxxx_EP.* or Sxxxx_PM.*
            if ((name[0] == 'S' || name[0] == 's') && strlen(name) >= 12) {
                char numBuf[5];
                memcpy(numBuf, name + 1, 4);
                numBuf[4] = '\0';
                uint16_t sid = (uint16_t)atoi(numBuf);
                if (sid >= maxSid) {
                    maxSid = sid;
                    if (latestBinOut && strstr(name, ".BIN")) {
                        strncpy(latestBinOut, name, len - 1);
                        latestBinOut[len - 1] = '\0';
                    }
                }
            }
        }
        entry.close();
    }
    root.close();

    lastSessionId = maxSid;
    nextSessionId = (maxSid < 9999) ? (maxSid + 1) : 1;
}

static bool loadSlotConfig(const char *fname, SystemConfig *out)
{
    File f = SD.open(fname, FILE_READ);
    if (!f) return false;
    if (f.size() != sizeof(SystemConfig)) {
        f.close();
        return false;
    }
    int n = f.read((uint8_t *)out, sizeof(SystemConfig));
    f.close();
    if (n != (int)sizeof(SystemConfig)) return false;
    return configValidate(out);
}

bool storageInit(SystemConfig *loadedCfg, bool *configRestored)
{
    if (configRestored) *configRestored = false;
    memset(&currentSummary, 0, sizeof(currentSummary));
    resetPhaseAccum(&epAccum);
    resetPhaseAccum(&pmAccum);

    if (!SD.begin(SDCARD_SS_PIN)) {
        sdReady = false;
        return false;
    }
    sdReady = true;

    // 1. Scan existing sessions and run power-loss recovery on latest BIN file
    char latestBin[16] = {0};
    scanDirectoryForSessions(latestBin, sizeof(latestBin));
    if (latestBin[0] != '\0') {
        uint32_t validRecs = 0;
        verifyBinFile(latestBin, &validRecs, true);
    }

    // 2. Load newest valid A/B config slot (CFG_A.BIN vs CFG_B.BIN)
    SystemConfig cfgA, cfgB;
    bool okA = loadSlotConfig("CFG_A.BIN", &cfgA);
    bool okB = loadSlotConfig("CFG_B.BIN", &cfgB);

    if (loadedCfg && (okA || okB)) {
        if (okA && (!okB || cfgA.seq_num >= cfgB.seq_num)) {
            *loadedCfg = cfgA;
            nextCfgSlot = 1; // Next save goes to B
        } else {
            *loadedCfg = cfgB;
            nextCfgSlot = 0; // Next save goes to A
        }
        if (configRestored) *configRestored = true;
    }

    return true;
}

bool storageIsReady(void)
{
    return sdReady;
}

uint16_t storageAllocSessionId(void)
{
    uint16_t id = nextSessionId;
    lastSessionId = id;
    nextSessionId = (nextSessionId < 9999) ? (nextSessionId + 1) : 1;
    return id;
}

uint16_t storageGetLastSessionId(void)
{
    return lastSessionId;
}

bool storageSaveConfig(SystemConfig *cfg)
{
    if (!sdReady || !cfg) return false;
    cfg->magic = CONFIG_MAGIC;
    ++(cfg->seq_num);
    cfg->crc32 = crc32_calc((const uint8_t *)cfg,
                            sizeof(SystemConfig) - sizeof(uint32_t));

    const char *slot = (nextCfgSlot == 0) ? "CFG_A.BIN" : "CFG_B.BIN";
    SD.remove(slot);
    File f = SD.open(slot, FILE_WRITE);
    if (!f) return false;

    size_t written = f.write((const uint8_t *)cfg, sizeof(SystemConfig));
    f.flush();
    f.close();

    if (written == sizeof(SystemConfig)) {
        nextCfgSlot ^= 1U;
        return true;
    }
    return false;
}

bool storageStartSession(uint16_t sessionId, SessionPhase phase,
                         const SystemConfig &cfg, const char *devUUID)
{
    if (!sdReady) return false;
    storageEndSession();

    activeSid   = sessionId;
    activePhase = phase;
    if (phase == PHASE_EPISODE) {
        resetPhaseAccum(&epAccum);
        resetPhaseAccum(&pmAccum);
        currentSummary.session_id = sessionId;
        memset(&currentSummary.episode, 0, sizeof(PhaseStats));
        memset(&currentSummary.post_med, 0, sizeof(PhaseStats));
    } else if (phase == PHASE_POST_MED) {
        resetPhaseAccum(&pmAccum);
    }

    char fname[16];
    bool wantCsv = (cfg.storage_format == FMT_CSV ||
                    cfg.storage_format == FMT_BOTH ||
                    cfg.storage_format == FMT_ALL);
    bool wantBin = (cfg.storage_format == FMT_BIN ||
                    cfg.storage_format == FMT_BOTH ||
                    cfg.storage_format == FMT_ALL);
    bool wantJsl = (cfg.storage_format == FMT_ALL);

    if (wantCsv) {
        buildFilename(fname, sizeof(fname), sessionId, phase, "CSV");
        csvFile = SD.open(fname, FILE_WRITE);
        if (csvFile) {
            csvOpen = true;
            if (csvFile.size() == 0) {
                char hdr[160];
                snprintf(hdr, sizeof(hdr),
                         "# ECNG3006_PPG,DEV=%s,PAT=%s,FW=%s,CAL_A=%.2f,CAL_B=%.2f,HR_ERR=%u,SPO2_ERR=%u",
                         devUUID ? devUUID : "UNKNOWN",
                         cfg.patient_id, FW_VERSION,
                         (double)cfg.cal_a, (double)cfg.cal_b,
                         (unsigned)cfg.hr_err_bpm, (unsigned)cfg.spo2_err_pct);
                csvFile.println(hdr);
                csvFile.println("iso_time,unix_time,seq,phase,hr_bpm,spo2_pct,rr_bpm,quality,r_ratio,vbat,flags");
                csvFile.flush();
            }
        }
    }

    if (wantBin) {
        buildFilename(fname, sizeof(fname), sessionId, phase, "BIN");
        binFile = SD.open(fname, FILE_WRITE);
        if (binFile) {
            binOpen = true;
        }
    }

    if (wantJsl) {
        buildFilename(fname, sizeof(fname), sessionId, phase, "JSL");
        jslFile = SD.open(fname, FILE_WRITE);
        if (jslFile) {
            jslOpen = true;
        }
    }

    return (csvOpen || binOpen || jslOpen);
}

bool storageWriteRecord(const VitalsSnapshot &v, const SystemConfig &cfg)
{
    (void)cfg;
    if (!sdReady) return false;
    bool ok = false;

    if (activePhase == PHASE_EPISODE)      updatePhaseAccum(&epAccum, v);
    else if (activePhase == PHASE_POST_MED) updatePhaseAccum(&pmAccum, v);

    char iso[24];
    formatIsoTimestamp(v.unix_time, iso, sizeof(iso));
    const char *pStr = (v.phase == PHASE_POST_MED) ? "PM" : "EP";

    if (csvOpen) {
        char row[128];
        snprintf(row, sizeof(row),
                 "%s,%lu,%u,%s,%u,%u,%u,%u,%.3f,%.2f,0x%02X",
                 iso, (unsigned long)v.unix_time, (unsigned)v.seq, pStr,
                 (unsigned)v.hr_bpm, (unsigned)v.spo2_pct, (unsigned)v.rr_bpm,
                 (unsigned)v.quality, (double)v.r_ratio, (double)v.vbat,
                 (unsigned)v.flags);
        csvFile.println(row);
        csvFile.flush(); // Q6 power-loss safety
        ok = true;
    }

    if (binOpen) {
        LogRecord rec;
        rec.magic     = LOG_RECORD_MAGIC;
        rec.unix_time = v.unix_time;
        rec.seq       = v.seq;
        rec.hr_bpm    = v.hr_bpm;
        rec.spo2_pct  = v.spo2_pct;
        rec.rr_bpm    = v.rr_bpm;
        rec.flags     = v.flags;
        rec.phase     = v.phase;
        rec.quality   = v.quality;
        rec.crc32     = crc32_calc((const uint8_t *)&rec,
                                   sizeof(LogRecord) - sizeof(uint32_t));
        binFile.write((const uint8_t *)&rec, sizeof(LogRecord));
        binFile.flush(); // Q6 power-loss safety
        ok = true;
    }

    if (jslOpen) {
        char jrow[160];
        snprintf(jrow, sizeof(jrow),
                 "{\"ts\":\"%s\",\"seq\":%u,\"phase\":\"%s\",\"hr\":%u,\"spo2\":%u,\"rr\":%u,\"q\":%u,\"flags\":%u}",
                 iso, (unsigned)v.seq, pStr,
                 (unsigned)v.hr_bpm, (unsigned)v.spo2_pct, (unsigned)v.rr_bpm,
                 (unsigned)v.quality, (unsigned)v.flags);
        jslFile.println(jrow);
        jslFile.flush();
        ok = true;
    }

    return ok;
}

void storageEndSession(void)
{
    if (csvOpen) { csvFile.flush(); csvFile.close(); csvOpen = false; }
    if (binOpen) { binFile.flush(); binFile.close(); binOpen = false; }
    if (jslOpen) { jslFile.flush(); jslFile.close(); jslOpen = false; }

    if (activePhase == PHASE_EPISODE) {
        currentSummary.episode = finalizeAccum(epAccum);
    } else if (activePhase == PHASE_POST_MED) {
        currentSummary.post_med = finalizeAccum(pmAccum);
    }
    activePhase = PHASE_NONE;
}

SessionSummary storageGetLastSummary(void)
{
    if (activePhase == PHASE_EPISODE) {
        currentSummary.episode = finalizeAccum(epAccum);
    } else if (activePhase == PHASE_POST_MED) {
        currentSummary.post_med = finalizeAccum(pmAccum);
    }
    return currentSummary;
}

static void listFilesToComms(void)
{
    if (!sdReady) {
        commsPrintLine("ERR: SD not mounted");
        return;
    }
    commsPrintLine("--- SD Card Files ---");
    File root = SD.open("/");
    if (!root) {
        commsPrintLine("ERR: cannot open root");
        return;
    }
    uint16_t count = 0;
    while (true) {
        File entry = root.openNextFile();
        if (!entry) break;
        if (!entry.isDirectory()) {
            commsPrintf("  %-14s  %lu bytes", entry.name(), (unsigned long)entry.size());
            ++count;
        }
        entry.close();
    }
    root.close();
    commsPrintf("Total: %u file(s)", (unsigned)count);
}

static void dumpFileToComms(const char *filename)
{
    if (!sdReady) {
        commsPrintLine("ERR: SD not mounted");
        return;
    }
    if (!filename || filename[0] == '\0') {
        commsPrintLine("ERR: missing filename");
        return;
    }

    File f = SD.open(filename, FILE_READ);
    if (!f) {
        commsPrintf("ERR: file '%s' not found", filename);
        return;
    }

    bool isBin = (strstr(filename, ".BIN") != nullptr || strstr(filename, ".bin") != nullptr);
    commsPrintf("--- BEGIN %s (%lu bytes) ---", filename, (unsigned long)f.size());

    if (isBin) {
        LogRecord rec;
        uint32_t idx = 0;
        uint32_t bad = 0;
        while (f.read((uint8_t *)&rec, sizeof(LogRecord)) == (int)sizeof(LogRecord)) {
            uint32_t calc = crc32_calc((const uint8_t *)&rec, sizeof(LogRecord) - sizeof(uint32_t));
            bool crcOk = (rec.magic == LOG_RECORD_MAGIC && calc == rec.crc32);
            if (!crcOk) ++bad;
            char iso[24];
            formatIsoTimestamp(rec.unix_time, iso, sizeof(iso));
            commsPrintf("#%lu %s seq=%u ph=%u HR=%u SpO2=%u RR=%u Q=%u flg=0x%02X CRC=%s",
                        (unsigned long)idx++, iso, (unsigned)rec.seq, (unsigned)rec.phase,
                        (unsigned)rec.hr_bpm, (unsigned)rec.spo2_pct, (unsigned)rec.rr_bpm,
                        (unsigned)rec.quality, (unsigned)rec.flags, crcOk ? "OK" : "FAIL");
        }
        commsPrintf("--- END BIN (records=%lu, crc_fail=%lu) ---",
                    (unsigned long)idx, (unsigned long)bad);
    } else {
        char line[160];
        size_t pos = 0;
        while (f.available()) {
            int c = f.read();
            if (c < 0) break;
            if (c == '\r') continue;
            if (c == '\n') {
                line[pos] = '\0';
                commsPrintLine(line);
                pos = 0;
            } else if (pos < sizeof(line) - 1) {
                line[pos++] = (char)c;
            }
        }
        if (pos > 0) {
            line[pos] = '\0';
            commsPrintLine(line);
        }
        commsPrintf("--- END %s ---", filename);
    }
    f.close();
}

static void printLastSummaryToComms(void)
{
    SessionSummary s = storageGetLastSummary();
    commsPrintf("--- Session S%04u Summary (Wertheim et al. Comparison) ---",
                (unsigned)s.session_id);
    if (s.episode.count > 0) {
        float ratioEp = (s.episode.mean_rr > 0.1f) ? (s.episode.mean_hr / s.episode.mean_rr) : 0.0f;
        commsPrintf("  Episode (n=%u): meanHR=%.1f bpm, meanSpO2=%.1f%% (min %u%%), meanRR=%.1f, HR/RR=%.2f",
                    (unsigned)s.episode.count, (double)s.episode.mean_hr,
                    (double)s.episode.mean_spo2, (unsigned)s.episode.min_spo2,
                    (double)s.episode.mean_rr, (double)ratioEp);
    } else {
        commsPrintLine("  Episode: no records");
    }
    if (s.post_med.count > 0) {
        float ratioPm = (s.post_med.mean_rr > 0.1f) ? (s.post_med.mean_hr / s.post_med.mean_rr) : 0.0f;
        commsPrintf("  Post-Med (n=%u): meanHR=%.1f bpm, meanSpO2=%.1f%% (min %u%%), meanRR=%.1f, HR/RR=%.2f",
                    (unsigned)s.post_med.count, (double)s.post_med.mean_hr,
                    (double)s.post_med.mean_spo2, (unsigned)s.post_med.min_spo2,
                    (double)s.post_med.mean_rr, (double)ratioPm);
    } else {
        commsPrintLine("  Post-Med: no records");
    }
}

void storageHandleRequest(const LogRequest &req, const char *devUUID)
{
    SystemConfig cfg;
    configGet(&cfg);

    switch (req.cmd) {
        case LOG_CMD_START_SESSION:
            storageStartSession(req.session_id, req.phase, cfg, devUUID);
            break;
        case LOG_CMD_RECORD:
            storageWriteRecord(req.vitals, cfg);
            break;
        case LOG_CMD_END_SESSION:
            storageEndSession();
            break;
        case LOG_CMD_SAVE_CONFIG: {
            SystemConfig baseCfg;
            configGetBase(&baseCfg);
            storageSaveConfig(&baseCfg);
            configSet(&baseCfg);
            break;
        }
        case LOG_CMD_LIST_FILES:
            listFilesToComms();
            break;
        case LOG_CMD_DUMP_FILE:
            dumpFileToComms(req.filename);
            break;
        case LOG_CMD_LAST_SUMMARY:
            printLastSummaryToComms();
            break;
        default:
            break;
    }

    if (req.done_sem) {
        xSemaphoreGive((SemaphoreHandle_t)req.done_sem);
    }
}
