#pragma once

#include "types.h"

/**
 * @brief Initializes DSP filter states and sliding buffers.
 */
void dspInit(void);

/**
 * @brief Resets filters, peak detector, and respiratory buffers for a new session/phase.
 */
void dspReset(void);

/**
 * @brief Pushes a single 100 Hz dual-channel sample through DC/bandpass filters
 *        and updates beat-to-beat peak detection and 1-second RMS accumulators.
 */
void dspPushSample(uint16_t ir, uint16_t red, uint32_t timestamp_ms);

/**
 * @brief Computes HR (bpm), SpO2 (%), RR (breaths/min), and signal quality
 *        over the latest 1-second window. Resets 1-second RMS accumulators.
 * @return true if finger is present and vitals are valid.
 */
bool dspComputeVitals(const SystemConfig &cfg, VitalsSnapshot *out);

/**
 * @brief Returns true if the current IR DC signal and perfusion indicate finger placement.
 */
bool dspIsFingerDetected(void);

/**
 * @brief Generates a synthetic pediatric PPG sample (125 bpm HR, 28 br/min RR, ~96% SpO2)
 *        for bench testing without a finger clip.
 */
void dspGenerateSimSample(uint16_t *outIr, uint16_t *outRed, uint32_t timestamp_ms);
