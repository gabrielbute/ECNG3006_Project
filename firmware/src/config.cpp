#include "config.h"
#include "crc.h"
#include "pins.h"
#include <FreeRTOS_SAMD21.h>
#include <string.h>

static SystemConfig activeConfig;
static SemaphoreHandle_t configMutex = nullptr;

void configSetDefaults(SystemConfig *cfg)
{
    if (!cfg) return;
    memset(cfg, 0, sizeof(SystemConfig));
    cfg->magic               = CONFIG_MAGIC;
    cfg->seq_num             = 1;
    cfg->log_interval_s      = 1;          // Q2/Q8: 1 s default
    cfg->max_readings        = 60;         // Q8: up to 60 stored per phase
    cfg->storage_format      = FMT_BOTH;   // Q2: CSV + BIN
    cfg->episode_dur_s       = 30;         // Scenario: 30 s episode
    cfg->post_delay_s        = 600;        // Scenario: 10 min post-meds
    cfg->post_dur_s          = 30;         // Scenario: 30 s post-meds reading
    cfg->cal_a               = 110.0f;     // Initial empirical SpO2 intercept
    cfg->cal_b               = 25.0f;      // Initial empirical SpO2 slope
    cfg->adc_scale           = 1.0f;       // 1.0 direct 0-3.3V, 3.0 with 20k/10k divider
    cfg->hr_err_bpm          = 3;          // Q1/Q5 guard band
    cfg->spo2_err_pct        = 2;          // Q1/Q5 guard band
    cfg->spo2_caution_lim    = 92;         // BTS/SIGN severe asthma SpO2 limit
    cfg->spo2_urgent_lim     = 90;         // Critical hypoxia limit
    cfg->hr_high_caution_lim = 140;        // Pediatric severe tachycardia limit
    cfg->hr_high_urgent_lim  = 180;        // Critical tachycardia limit
    cfg->hr_low_urgent_lim   = 60;         // Pediatric bradycardia limit
    strncpy(cfg->patient_id, "PT001", sizeof(cfg->patient_id) - 1);
    cfg->pin_hash            = pinHash("1234");
    cfg->crc32               = crc32_calc((const uint8_t *)cfg,
                                          sizeof(SystemConfig) - sizeof(uint32_t));
}

bool configValidate(const SystemConfig *cfg)
{
    if (!cfg) return false;
    if (cfg->magic != CONFIG_MAGIC) return false;
    uint32_t expected = crc32_calc((const uint8_t *)cfg,
                                   sizeof(SystemConfig) - sizeof(uint32_t));
    if (cfg->crc32 != expected) return false;
    if (cfg->log_interval_s < 1 || cfg->log_interval_s > 60) return false;
    if (cfg->max_readings < 1 || cfg->max_readings > 3600) return false;
    if (cfg->storage_format > FMT_ALL) return false;
    return true;
}

void configInit(void)
{
    if (!configMutex) {
        configMutex = xSemaphoreCreateMutex();
    }
    configSetDefaults(&activeConfig);
}

uint8_t configReadDipMask(void)
{
    uint8_t mask = 0;
    if (digitalRead(PIN_DIP_0) == LOW) mask |= (1U << 0);
    if (digitalRead(PIN_DIP_1) == LOW) mask |= (1U << 1);
    if (digitalRead(PIN_DIP_2) == LOW) mask |= (1U << 2);
    if (digitalRead(PIN_DIP_3) == LOW) mask |= (1U << 3);
    return mask;
}

bool configDipRawStreamEnabled(void)
{
    return digitalRead(PIN_DIP_3) == LOW;
}

void configGetBase(SystemConfig *outCfg)
{
    if (!outCfg) return;
    if (configMutex && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        xSemaphoreTake(configMutex, portMAX_DELAY);
        *outCfg = activeConfig;
        xSemaphoreGive(configMutex);
    } else {
        *outCfg = activeConfig;
    }
}

void configGet(SystemConfig *outCfg)
{
    configGetBase(outCfg);
    if (!outCfg) return;

    uint8_t dip = configReadDipMask();
    if (dip & (1U << 0)) {
        outCfg->post_delay_s = 15;       // Fast demo mode: 15 s instead of 10 min
    }
    if (dip & (1U << 1)) {
        outCfg->storage_format = FMT_ALL; // Log CSV + BIN + JSONL
    }
    if (dip & (1U << 2)) {
        outCfg->log_interval_s = 5;      // 5 s interval override
    }
}

bool configSet(const SystemConfig *newCfg)
{
    if (!newCfg) return false;
    SystemConfig copy = *newCfg;
    copy.magic = CONFIG_MAGIC;
    if (copy.log_interval_s < 1 || copy.log_interval_s > 60) return false;
    if (copy.max_readings < 1 || copy.max_readings > 3600) return false;
    if (copy.storage_format > FMT_ALL) return false;
    if (copy.episode_dur_s < 5 || copy.episode_dur_s > 600) return false;
    if (copy.post_delay_s < 5 || copy.post_delay_s > 3600) return false;
    if (copy.post_dur_s < 5 || copy.post_dur_s > 600) return false;

    copy.crc32 = crc32_calc((const uint8_t *)&copy,
                            sizeof(SystemConfig) - sizeof(uint32_t));

    if (configMutex && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        xSemaphoreTake(configMutex, portMAX_DELAY);
        activeConfig = copy;
        xSemaphoreGive(configMutex);
    } else {
        activeConfig = copy;
    }
    return true;
}
