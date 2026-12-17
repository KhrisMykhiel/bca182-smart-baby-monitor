#ifndef AUDIO_CRY_H
#define AUDIO_CRY_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* ES8388 7-bit I2C address (0x10 when AD0=0, 0x11 when AD0=1) */
#define ES8388_ADDR_DEFAULT     0x10U

/* 8000 Hz sampling, 256 stereo samples = 32 ms per analysis frame */
#define CRY_SAMPLE_RATE_HZ      8000U
#define CRY_FRAME_LEN           256U

/* Cry detection thresholds (tune after checking your quiet room RMS) */
#define CRY_RMS_THRESHOLD       180.0f  /* Minimum 16-bit AC RMS above room noise */
#define CRY_ZCR_MIN_HZ          220.0f  /* Reject low-frequency fan/bump rumble */
#define CRY_ZCR_MAX_HZ          1600.0f /* Reject high-frequency hiss/static */
#define CRY_BAND_RATIO_MIN      0.28f   /* Min energy share in 400-850 Hz cry bands */
#define CRY_SCORE_TRIGGER       45U     /* Alert trigger (~400 ms sustained crying) */
#define CRY_SCORE_CLEAR         10U     /* Hysteresis release threshold */

typedef struct {
    float rms;              /* AC RMS amplitude (16-bit PCM units) */
    float dbfs;             /* Relative level in dBFS (-90 dB quiet .. 0 dB full) */
    float zcr_hz;           /* Estimated fundamental zero-crossing frequency (Hz) */
    float cry_band_ratio;   /* Ratio of 400/525/850 Hz energy to total frame energy */
    uint8_t cry_score;      /* Temporal persistence score (0..100) */
    bool codec_ok;          /* True if ES8388 responded on I2C */
    bool cry_detected;      /* Active baby cry alert state */
} CryTelemetry_t;

void AudioCry_Init(void);
void AudioCry_GetTelemetry(CryTelemetry_t *out);
const char *AudioCry_GetDebugInfo(int16_t *out_l, int16_t *out_r);

#endif /* AUDIO_CRY_H */