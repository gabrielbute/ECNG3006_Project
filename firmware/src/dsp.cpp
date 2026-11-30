#include "dsp.h"
#include "pins.h"
#include <math.h>
#include <string.h>

// ----------------------------------------------------------------------------
// 2nd-Order IIR Biquad Filter Helper (Direct Form II Transposed)
// ----------------------------------------------------------------------------
struct Biquad {
    float b0, b1, b2, a1, a2;
    float z1, z2;

    void reset(void) {
        z1 = 0.0f;
        z2 = 0.0f;
    }

    float step(float x) {
        float y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
};

// Bandpass = 0.5 Hz HPF -> 4.5 Hz LPF at fs = 100 Hz
static Biquad makeHpf05(void) {
    return { 0.978031f, -1.956062f, 0.978031f, -1.955579f, 0.956544f, 0.0f, 0.0f };
}

static Biquad makeLpf45(void) {
    return { 0.016582f, 0.033164f, 0.016582f, -1.604127f, 0.670456f, 0.0f, 0.0f };
}

struct ChannelState {
    float  dc;
    float  acSqSum;
    float  acPeakEnv;
    Biquad hpf;
    Biquad lpf;
};

static ChannelState chIr;
static ChannelState chRed;
static uint16_t windowSamples = 0;
static uint32_t lastSampleMs  = 0;

// Adaptive Peak Detector for HR (40 - 220 bpm -> IBI 272 - 1500 ms)
static constexpr uint8_t IBI_BUF_LEN = 8;
static uint16_t ibiBuf[IBI_BUF_LEN];
static uint8_t  ibiCount     = 0;
static uint8_t  ibiWriteIdx  = 0;
static uint32_t lastPeakMs   = 0;
static float    prevAc1      = 0.0f;
static float    prevAc2      = 0.0f;
static uint32_t prevAc2Ms    = 0;

// Respiratory Rate (Wertheim et al., 2013): 10 Hz envelope -> 0.1-0.6 Hz BPF
static constexpr uint8_t RR_DECIM_N   = 10;     // 100 Hz -> 10 Hz
static constexpr uint8_t RR_BUF_LEN   = 120;    // 12 seconds @ 10 Hz
static float    rrBuf[RR_BUF_LEN];
static uint8_t  rrWriteIdx   = 0;
static uint8_t  rrCount      = 0;
static uint8_t  rrDecimCnt   = 0;
static float    rrFastLp     = 0.0f;
static float    rrSlowLp     = 0.0f;
static float    rrAccum      = 0.0f;

static void sortU16(uint16_t *arr, uint8_t n)
{
    for (uint8_t i = 1; i < n; ++i) {
        uint16_t key = arr[i];
        int8_t j = (int8_t)i - 1;
        while (j >= 0 && arr[j] > key) {
            arr[j + 1] = arr[j];
            --j;
        }
        arr[j + 1] = key;
    }
}

void dspReset(void)
{
    chIr.dc        = 0.0f;
    chIr.acSqSum   = 0.0f;
    chIr.acPeakEnv = 10.0f;
    chIr.hpf       = makeHpf05();
    chIr.lpf       = makeLpf45();

    chRed.dc        = 0.0f;
    chRed.acSqSum   = 0.0f;
    chRed.acPeakEnv = 10.0f;
    chRed.hpf       = makeHpf05();
    chRed.lpf       = makeLpf45();

    windowSamples = 0;
    lastSampleMs  = 0;

    memset(ibiBuf, 0, sizeof(ibiBuf));
    ibiCount    = 0;
    ibiWriteIdx = 0;
    lastPeakMs  = 0;
    prevAc1     = 0.0f;
    prevAc2     = 0.0f;
    prevAc2Ms   = 0;

    memset(rrBuf, 0, sizeof(rrBuf));
    rrWriteIdx = 0;
    rrCount    = 0;
    rrDecimCnt = 0;
    rrFastLp   = 0.0f;
    rrSlowLp   = 0.0f;
    rrAccum    = 0.0f;
}

void dspInit(void)
{
    dspReset();
}

void dspPushSample(uint16_t ir, uint16_t red, uint32_t timestamp_ms)
{
    float irF  = (float)ir;
    float redF = (float)red;

    if (chIr.dc < 1.0f)  chIr.dc  = irF;
    if (chRed.dc < 1.0f) chRed.dc = redF;

    // Exponential moving average DC baseline (tau ~ 1.0 s @ 100 Hz)
    constexpr float DC_ALPHA = 0.01f;
    chIr.dc  = (1.0f - DC_ALPHA) * chIr.dc  + DC_ALPHA * irF;
    chRed.dc = (1.0f - DC_ALPHA) * chRed.dc + DC_ALPHA * redF;

    // 2nd-order Butterworth bandpass (0.5 - 4.5 Hz)
    float irAc  = chIr.lpf.step(chIr.hpf.step(irF));
    float redAc = chRed.lpf.step(chRed.hpf.step(redF));

    chIr.acSqSum  += irAc * irAc;
    chRed.acSqSum += redAc * redAc;
    ++windowSamples;
    lastSampleMs = timestamp_ms;

    // Track peak envelope for adaptive peak detection threshold
    float absIr = fabsf(irAc);
    if (absIr > chIr.acPeakEnv) {
        chIr.acPeakEnv = 0.85f * chIr.acPeakEnv + 0.15f * absIr;
    } else {
        chIr.acPeakEnv = 0.995f * chIr.acPeakEnv + 0.005f * absIr;
    }

    // Peak detection: local maximum prevAc1 > prevAc2 and prevAc1 > irAc
    float thresh = 0.35f * chIr.acPeakEnv;
    if (thresh < 6.0f) thresh = 6.0f;

    if (windowSamples > 3 && prevAc1 > prevAc2 && prevAc1 > irAc && prevAc1 > thresh) {
        uint32_t peakTime = prevAc2Ms;
        if (lastPeakMs > 0) {
            uint32_t ibi = peakTime - lastPeakMs;
            // Refractory period 250 ms; max beat interval 1600 ms (37.5 bpm)
            if (ibi >= 250 && ibi <= 1600) {
                ibiBuf[ibiWriteIdx] = (uint16_t)ibi;
                ibiWriteIdx = (ibiWriteIdx + 1) % IBI_BUF_LEN;
                if (ibiCount < IBI_BUF_LEN) ++ibiCount;
                lastPeakMs = peakTime;
            } else if (ibi > 1600) {
                // Re-sync after finger loss or pause
                lastPeakMs = peakTime;
            }
        } else {
            lastPeakMs = peakTime;
        }
    }
    prevAc2   = prevAc1;
    prevAc2Ms = timestamp_ms;
    prevAc1   = irAc;

    // Respiratory modulation extraction (decimate 100 Hz -> 10 Hz)
    rrAccum += irF;
    ++rrDecimCnt;
    if (rrDecimCnt >= RR_DECIM_N) {
        float mean10Hz = rrAccum / (float)RR_DECIM_N;
        rrAccum = 0.0f;
        rrDecimCnt = 0;

        if (rrFastLp < 1.0f) {
            rrFastLp = mean10Hz;
            rrSlowLp = mean10Hz;
        }
        // ~0.6 Hz LPF (alpha = 0.30 @ 10 Hz) - ~0.08 Hz baseline LPF (alpha = 0.05)
        rrFastLp = 0.70f * rrFastLp + 0.30f * mean10Hz;
        rrSlowLp = 0.95f * rrSlowLp + 0.05f * mean10Hz;

        rrBuf[rrWriteIdx] = rrFastLp - rrSlowLp;
        rrWriteIdx = (rrWriteIdx + 1) % RR_BUF_LEN;
        if (rrCount < RR_BUF_LEN) ++rrCount;
    }
}

bool dspIsFingerDetected(void)
{
    // Valid ADC DC range for 12-bit (0..4095): ignore open/railed inputs
    bool dcOk = (chIr.dc >= 200.0f && chIr.dc <= 3900.0f &&
                 chRed.dc >= 200.0f && chRed.dc <= 3900.0f);
    bool acOk = (chIr.acPeakEnv >= 6.0f);
    return dcOk && acOk;
}

static uint8_t estimateRespRateBpm(void)
{
    // Need at least 8 s (80 samples @ 10 Hz) for a reliable breath count
    if (rrCount < 80) return 0;

    float ordered[RR_BUF_LEN];
    uint8_t n = rrCount;
    uint8_t start = (rrCount < RR_BUF_LEN) ? 0 : rrWriteIdx;
    float mean = 0.0f;
    for (uint8_t i = 0; i < n; ++i) {
        ordered[i] = rrBuf[(start + i) % RR_BUF_LEN];
        mean += ordered[i];
    }
    mean /= (float)n;

    // Positive-slope zero crossings with minimum 1.0 s (10 samples) spacing
    uint8_t crossings = 0;
    int16_t lastCross = -20;
    for (uint8_t i = 1; i < n; ++i) {
        float prev = ordered[i - 1] - mean;
        float curr = ordered[i] - mean;
        if (prev <= 0.0f && curr > 0.0f && ((int16_t)i - lastCross) >= 10) {
            ++crossings;
            lastCross = (int16_t)i;
        }
    }

    float durationMin = ((float)n / 10.0f) / 60.0f;
    float rr = (float)crossings / durationMin;
    if (rr < 8.0f || rr > 60.0f) return 0;
    return (uint8_t)lroundf(rr);
}

bool dspComputeVitals(const SystemConfig &cfg, VitalsSnapshot *out)
{
    if (!out) return false;
    memset(out, 0, sizeof(VitalsSnapshot));

    if (windowSamples == 0) {
        out->valid = false;
        out->flags |= FLAG_FINGER_OFF;
        return false;
    }

    float acIrRms  = sqrtf(chIr.acSqSum  / (float)windowSamples);
    float acRedRms = sqrtf(chRed.acSqSum / (float)windowSamples);

    // Reset 1-second RMS accumulators for next interval
    chIr.acSqSum  = 0.0f;
    chRed.acSqSum = 0.0f;
    windowSamples = 0;

    bool dcOk = (chIr.dc >= 200.0f && chIr.dc <= 3900.0f &&
                 chRed.dc >= 200.0f && chRed.dc <= 3900.0f);
    bool acOk = (acIrRms >= 3.0f && acRedRms >= 2.0f);

    if (!dcOk || !acOk || ibiCount == 0) {
        out->valid   = false;
        out->quality = 0;
        out->flags  |= FLAG_FINGER_OFF;
        return false;
    }

    // Stale beat check (> 2.2 s since last detected peak -> finger removed)
    if (lastPeakMs > 0 && (lastSampleMs - lastPeakMs) > 2200) {
        out->valid   = false;
        out->quality = 10;
        out->flags  |= FLAG_FINGER_OFF;
        return false;
    }

    // Median IBI -> HR (bpm)
    uint16_t sortedIbi[IBI_BUF_LEN];
    memcpy(sortedIbi, ibiBuf, ibiCount * sizeof(uint16_t));
    sortU16(sortedIbi, ibiCount);
    uint16_t medIbi = sortedIbi[ibiCount / 2];
    float hrF = 60000.0f / (float)medIbi;
    if (hrF < 35.0f) hrF = 35.0f;
    if (hrF > 220.0f) hrF = 220.0f;

    // Ratio-of-Ratios R = (AC_red / DC_red) / (AC_ir / DC_ir)
    float piIr  = acIrRms  / chIr.dc;
    float piRed = acRedRms / chRed.dc;
    float R     = (piIr > 1e-6f) ? (piRed / piIr) : 0.0f;
    float spo2F = cfg.cal_a - cfg.cal_b * R;
    if (spo2F < 70.0f)  spo2F = 70.0f;
    if (spo2F > 100.0f) spo2F = 100.0f;

    // Signal quality metric (0..100) from perfusion index & IBI consistency
    float piPct = piIr * 100.0f;
    int16_t q = (int16_t)(piPct * 20.0f);
    if (ibiCount >= 3) {
        uint16_t spread = sortedIbi[ibiCount - 1] - sortedIbi[0];
        if (spread < 120) q += 30;
        else if (spread < 250) q += 15;
    }
    if (q < 10)  q = 10;
    if (q > 100) q = 100;

    out->hr_bpm   = (uint8_t)lroundf(hrF);
    out->spo2_pct = (uint8_t)lroundf(spo2F);
    out->rr_bpm   = estimateRespRateBpm();
    out->r_ratio  = R;
    out->quality  = (uint8_t)q;
    out->valid    = true;
    return true;
}

void dspGenerateSimSample(uint16_t *outIr, uint16_t *outRed, uint32_t timestamp_ms)
{
    // Synthesizes a realistic pre-school child PPG:
    // HR = 125 bpm (2.083 Hz), RR = 28 breaths/min (0.467 Hz), R ~ 0.56 -> SpO2 ~ 96%
    float t = (float)timestamp_ms * 0.001f;
    constexpr float SIM_TWO_PI = 6.2831853f;

    // Cardiac pulse with systolic peak + mild dicrotic notch harmonic
    float phase = SIM_TWO_PI * (125.0f / 60.0f) * t;
    float pulse = 0.72f * sinf(phase) + 0.28f * sinf(2.0f * phase - 0.8f);

    // Respiratory baseline modulation (~28 breaths/min)
    float resp = 35.0f * sinf(SIM_TWO_PI * (28.0f / 60.0f) * t);

    float irDc  = 2100.0f + resp;
    float redDc = 1900.0f + resp * 0.8f;

    float irVal  = irDc  + 110.0f * pulse;
    float redVal = redDc +  55.8f * pulse; // (55.8/1900)/(110/2100) = 0.56 -> 110 - 25*0.56 = 96%

    if (outIr)  *outIr  = (uint16_t)irVal;
    if (outRed) *outRed = (uint16_t)redVal;
}
