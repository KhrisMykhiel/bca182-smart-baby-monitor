#include "audio_cry.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

extern void SharedI2C_Lock(void);
extern void SharedI2C_Unlock(void);

#ifndef M_PI
#define M_PI                    3.14159265358979323846f
#endif

#ifndef GPIO_AF5_I2S3ext
#define GPIO_AF5_I2S3ext        ((uint8_t)0x05U)
#endif

#define DMA_HALF0_FLAG          (1UL << 0)
#define DMA_HALF1_FLAG          (1UL << 1)

/* RT-Spark ES8388 7-bit I2C addresses (confirmed at 0x10 on PF1/PF0) */
#define ES8388_ADDR_7BIT_PRI    0x10U
#define ES8388_ADDR_7BIT_SEC    0x11U
#define ES8388_I2C_PORT         GPIOF
#define ES8388_SCL_PIN          GPIO_PIN_1
#define ES8388_SDA_PIN          GPIO_PIN_0

/* Baby-cry classifier thresholds (8 kHz, 256-sample / 32 ms frames) */
#define CRY_ABS_RMS_FLOOR       120.0f
#define CRY_SNR_MIN             1.85f
#define CRY_SNR_STRONG          2.8f
#define CRY_ZCR_MIN_HZ          350.0f
#define CRY_ZCR_MAX_HZ          2800.0f
#define CRY_BAND_MIN            0.34f
#define CRY_BAND_STRONG         0.46f
#define CRY_SCORE_TRIGGER       32U
#define CRY_SCORE_CLEAR         10U

typedef struct {
    const char *tag;
    bool use_pc11;
    uint32_t data_format;
    uint8_t reg_2b;
    uint8_t reg_00;
} AudioHwCandidate_t;

static const AudioHwCandidate_t kHwCandidates[] = {
    { "M1:PB4_16B_2B80", false, I2S_DATAFORMAT_16B,          0x80U, 0x12U },
    { "M2:PB4_16B_2BC0", false, I2S_DATAFORMAT_16B,          0xC0U, 0x12U },
    { "M3:PB4_16B_2B00", false, I2S_DATAFORMAT_16B,          0x00U, 0x12U },
    { "M4:PB4_16E_2B80", false, I2S_DATAFORMAT_16B_EXTENDED, 0x80U, 0x12U },
    { "M5:PB4_16E_2BC0", false, I2S_DATAFORMAT_16B_EXTENDED, 0xC0U, 0x12U },
    { "M6:C11_16B_2B80", true,  I2S_DATAFORMAT_16B,          0x80U, 0x12U }
};

static I2S_HandleTypeDef hi2s3;
static DMA_HandleTypeDef hdma_i2s3_tx;
static DMA_HandleTypeDef hdma_i2s3_rx;

/* Double-buffered 16 kHz stereo DMA arrays (decimated 2:1 to 8 kHz mono) */
static uint16_t i2s_tx_buf[CRY_FRAME_LEN * 8U] = {0};
static uint16_t i2s_rx_buf[CRY_FRAME_LEN * 8U] = {0};

static TaskHandle_t cry_task_handle = NULL;
static volatile CryTelemetry_t latest_telemetry = {0};
static volatile int16_t debug_raw_l = 0;
static volatile int16_t debug_raw_r = 0;
static volatile uint32_t dma_isr_count = 0;

static char codec_pin_info[36] = "BOOT";
static bool es8388_ready = false;
static uint8_t codec_addr = ES8388_ADDR_7BIT_PRI;
static uint8_t current_0a = 0x00U;
static bool alc_enabled = false;
static bool active_use_pc11 = false;
static uint8_t active_mode_idx = 0;

static char reg_fail_log[48] = "none";

/* Detector state */
static float noise_floor_rms = 180.0f;
static uint16_t calib_frames = 0;
static float calib_sum = 0.0f;
static uint8_t cry_score = 0;
static bool active_alert = false;
static uint32_t stuck_frame_counter = 0;

/* --- Mutex-Synchronized Open-Drain I2C for ES8388 on PF1 (SCL) / PF0 (SDA) --- */

static void codec_i2c_delay(void) {
    for (volatile uint32_t i = 0; i < 160; i++) {
        __NOP();
    }
}

static void i2c_acquire_pf(void) {
    SharedI2C_Lock();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    ES8388_I2C_PORT->OTYPER |= (GPIO_PIN_0 | GPIO_PIN_1);
    ES8388_I2C_PORT->PUPDR = (ES8388_I2C_PORT->PUPDR & ~0x0000000FUL) | 0x00000005UL;
    ES8388_I2C_PORT->BSRR = (GPIO_PIN_0 | GPIO_PIN_1);
    ES8388_I2C_PORT->MODER = (ES8388_I2C_PORT->MODER & ~0x0000000FUL) | 0x00000005UL;
    codec_i2c_delay();

    for (uint8_t i = 0; i < 9U; i++) {
        if (HAL_GPIO_ReadPin(ES8388_I2C_PORT, ES8388_SDA_PIN) == GPIO_PIN_SET) break;
        HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SCL_PIN, GPIO_PIN_RESET);
        codec_i2c_delay();
        HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SCL_PIN, GPIO_PIN_SET);
        codec_i2c_delay();
    }
}

static void i2c_release_pf(void) {
    ES8388_I2C_PORT->BSRR = (GPIO_PIN_0 | GPIO_PIN_1);
    codec_i2c_delay();
    SharedI2C_Unlock();
}

static void i2c_raw_start(void) {
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SDA_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SCL_PIN, GPIO_PIN_SET);
    codec_i2c_delay();
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SDA_PIN, GPIO_PIN_RESET);
    codec_i2c_delay();
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SCL_PIN, GPIO_PIN_RESET);
    codec_i2c_delay();
}

static void i2c_raw_stop(void) {
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SDA_PIN, GPIO_PIN_RESET);
    codec_i2c_delay();
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SCL_PIN, GPIO_PIN_SET);
    codec_i2c_delay();
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SDA_PIN, GPIO_PIN_SET);
    codec_i2c_delay();
}

static bool i2c_raw_tx_byte(uint8_t byte) {
    for (uint8_t i = 0; i < 8; i++) {
        HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SDA_PIN,
                          (byte & 0x80U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        codec_i2c_delay();
        HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SCL_PIN, GPIO_PIN_SET);
        codec_i2c_delay();
        HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SCL_PIN, GPIO_PIN_RESET);
        byte <<= 1;
    }
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SDA_PIN, GPIO_PIN_SET);
    codec_i2c_delay();
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SCL_PIN, GPIO_PIN_SET);
    codec_i2c_delay();
    bool ack = (HAL_GPIO_ReadPin(ES8388_I2C_PORT, ES8388_SDA_PIN) == GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SCL_PIN, GPIO_PIN_RESET);
    codec_i2c_delay();
    return ack;
}

static uint8_t i2c_raw_rx_byte(bool send_ack) {
    uint8_t val = 0;
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SDA_PIN, GPIO_PIN_SET);
    for (uint8_t i = 0; i < 8; i++) {
        val <<= 1;
        HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SCL_PIN, GPIO_PIN_SET);
        codec_i2c_delay();
        if (HAL_GPIO_ReadPin(ES8388_I2C_PORT, ES8388_SDA_PIN) == GPIO_PIN_SET) {
            val |= 1U;
        }
        HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SCL_PIN, GPIO_PIN_RESET);
        codec_i2c_delay();
    }
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SDA_PIN, send_ack ? GPIO_PIN_RESET : GPIO_PIN_SET);
    codec_i2c_delay();
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SCL_PIN, GPIO_PIN_SET);
    codec_i2c_delay();
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SCL_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ES8388_I2C_PORT, ES8388_SDA_PIN, GPIO_PIN_SET);
    codec_i2c_delay();
    return val;
}

static bool es8388_write_reg(uint8_t addr7, uint8_t reg, uint8_t val) {
    i2c_acquire_pf();
    i2c_raw_start();
    bool ok = i2c_raw_tx_byte((uint8_t)(addr7 << 1)) &&
              i2c_raw_tx_byte(reg) &&
              i2c_raw_tx_byte(val);
    i2c_raw_stop();
    i2c_release_pf();
    return ok;
}

static bool es8388_read_reg(uint8_t addr7, uint8_t reg, uint8_t *out_val) {
    i2c_acquire_pf();
    i2c_raw_start();
    bool ok = i2c_raw_tx_byte((uint8_t)(addr7 << 1)) &&
              i2c_raw_tx_byte(reg);
    if (ok) {
        i2c_raw_start();
        ok = i2c_raw_tx_byte((uint8_t)((addr7 << 1) | 0x01U));
        if (ok) {
            *out_val = i2c_raw_rx_byte(false);
        }
    }
    i2c_raw_stop();
    i2c_release_pf();
    return ok;
}

static void record_reg_fail(uint8_t reg, uint8_t got) {
    char item[14];
    snprintf(item, sizeof(item), "%02X=%02X ", reg, got);
    if (strcmp(reg_fail_log, "none") == 0) {
        reg_fail_log[0] = '\0';
    }
    if (strlen(reg_fail_log) + strlen(item) < sizeof(reg_fail_log) - 1U) {
        strcat(reg_fail_log, item);
    }
}

static bool es8388_write_verify(uint8_t reg, uint8_t val) {
    uint8_t rb = 0xFFU;
    for (int tries = 0; tries < 3; tries++) {
        if (es8388_write_reg(codec_addr, reg, val) &&
            es8388_read_reg(codec_addr, reg, &rb) &&
            rb == val) {
            return true;
        }
    }
    record_reg_fail(reg, rb);
    return false;
}

static void apply_alc_mode(bool enable) {
    alc_enabled = enable;
    if (enable) {
        es8388_write_reg(codec_addr, 0x12, 0xE2); /* Stereo ALC */
        es8388_write_reg(codec_addr, 0x13, 0xA0);
        es8388_write_reg(codec_addr, 0x14, 0x12);
        es8388_write_reg(codec_addr, 0x15, 0x06);
        es8388_write_reg(codec_addr, 0x16, 0x00);
    } else {
        es8388_write_reg(codec_addr, 0x12, 0x00); /* Fixed +24 dB Mic PGA */
        es8388_write_reg(codec_addr, 0x16, 0x00);
    }
}

static bool init_es8388_codec(uint8_t reg00, uint8_t reg2b, uint8_t input_0a, bool use_alc) {
    strcpy(reg_fail_log, "none");

    codec_addr = ES8388_ADDR_7BIT_PRI;
    uint8_t verify = 0;
    if (!es8388_write_reg(codec_addr, 0x09, 0x88) ||
        !es8388_read_reg(codec_addr, 0x09, &verify) ||
        verify != 0x88U) {
        codec_addr = ES8388_ADDR_7BIT_SEC;
        if (!es8388_write_reg(codec_addr, 0x09, 0x88) ||
            !es8388_read_reg(codec_addr, 0x09, &verify) ||
            verify != 0x88U) {
            snprintf(codec_pin_info, sizeof(codec_pin_info), "I2C_ERR");
            return false;
        }
    }

    es8388_write_reg(codec_addr, 0x00, 0x80);
    vTaskDelay(pdMS_TO_TICKS(20));
    es8388_write_reg(codec_addr, 0x00, 0x00);
    vTaskDelay(pdMS_TO_TICKS(10));

    es8388_write_verify(0x02, 0xF3);
    es8388_write_verify(0x08, 0x00);
    es8388_write_verify(0x2B, reg2b);
    es8388_write_verify(0x00, reg00);
    es8388_write_verify(0x01, 0x50);
    es8388_write_verify(0x05, 0x00);
    es8388_write_verify(0x06, 0x00);

    /* DAC side (valid clock config, muted) */
    es8388_write_verify(0x17, 0x18);
    es8388_write_verify(0x18, 0x02);
    es8388_write_verify(0x1A, 0xC0);
    es8388_write_verify(0x1B, 0xC0);

    /* ADC side */
    current_0a = input_0a;
    es8388_write_verify(0x09, 0x88);          /* +24 dB Mic PGA */
    es8388_write_verify(0x0A, current_0a);    /* 0x00=LIN1/RIN1, 0x50=LIN2/RIN2 */
    es8388_write_verify(0x0B, 0x02);          /* Stereo, TRI=0 (ASDOUT active) */
    es8388_write_verify(0x0C, 0x0C);          /* 16-bit Philips I2S */
    es8388_write_verify(0x0D, 0x02);          /* MCLK/LRCK = 256 */
    es8388_write_verify(0x0E, 0x00);
    es8388_write_verify(0x0F, 0x00);          /* Unmuted */
    es8388_write_verify(0x10, 0x00);          /* 0 dB LADC */
    es8388_write_verify(0x11, 0x00);          /* 0 dB RADC */
    apply_alc_mode(use_alc);

    /* Power up ADC/MICBIAS -> release DLL/VREF -> release ADC/DAC state machines */
    es8388_write_verify(0x03, 0x00);
    es8388_write_verify(0x04, 0x3C);
    es8388_write_verify(0x02, 0x55);
    vTaskDelay(pdMS_TO_TICKS(40));
    es8388_write_verify(0x02, 0x00);
    vTaskDelay(pdMS_TO_TICKS(50));

    return true;
}

/* --- Non-Intrusive Hardware Diagnostic --- */

static void print_hardware_diagnostic(void) {
    uint32_t pb4_edges = 0, pb4_hi = 0, pc11_edges = 0, pc11_hi = 0;
    uint32_t sck_edges = 0, ws_edges = 0;
    uint16_t tog_a = 0, tog_b = 0, tog_c = 0;

    uint32_t prev_a = GPIOA->IDR;
    uint32_t prev_b = GPIOB->IDR;
    uint32_t prev_c = GPIOC->IDR;

    for (uint32_t i = 0; i < 4000U; i++) {
        uint32_t a = GPIOA->IDR;
        uint32_t b = GPIOB->IDR;
        uint32_t c = GPIOC->IDR;

        tog_a |= (uint16_t)((a ^ prev_a) & 0xFFFFU);
        tog_b |= (uint16_t)((b ^ prev_b) & 0xFFFFU);
        tog_c |= (uint16_t)((c ^ prev_c) & 0xFFFFU);

        if ((a ^ prev_a) & GPIO_PIN_15) ws_edges++;
        if ((b ^ prev_b) & GPIO_PIN_3)  sck_edges++;
        if ((b ^ prev_b) & GPIO_PIN_4)  pb4_edges++;
        if ((c ^ prev_c) & GPIO_PIN_11) pc11_edges++;
        if (b & GPIO_PIN_4)   pb4_hi++;
        if (c & GPIO_PIN_11)  pc11_hi++;

        prev_a = a;
        prev_b = b;
        prev_c = c;
    }

    uint8_t r08 = 0, r0a = 0, r0b = 0, r0f = 0, r10 = 0, r12 = 0;
    if (es8388_ready) {
        es8388_read_reg(codec_addr, 0x08, &r08);
        es8388_read_reg(codec_addr, 0x0A, &r0a);
        es8388_read_reg(codec_addr, 0x0B, &r0b);
        es8388_read_reg(codec_addr, 0x0F, &r0f);
        es8388_read_reg(codec_addr, 0x10, &r10);
        es8388_read_reg(codec_addr, 0x12, &r12);
    }

    printf("[AUDIO DIAG] %s (0x%02X) ALC=%s | SCK=%lu WS=%lu PB4=%lu(hi=%lu%%) PC11=%lu(hi=%lu%%) | Tog A=%04X B=%04X C=%04X | Regs 08=%02X 0A=%02X 0B=%02X 0F=%02X 10=%02X 12=%02X | Fail:%s\r\n",
           kHwCandidates[active_mode_idx].tag,
           (unsigned int)codec_addr,
           alc_enabled ? "ON" : "OFF",
           (unsigned long)sck_edges,
           (unsigned long)ws_edges,
           (unsigned long)pb4_edges,
           (unsigned long)((pb4_hi * 100UL) / 4000UL),
           (unsigned long)pc11_edges,
           (unsigned long)((pc11_hi * 100UL) / 4000UL),
           (unsigned int)tog_a,
           (unsigned int)tog_b,
           (unsigned int)tog_c,
           r08, r0a, r0b, r0f, r10, r12,
           reg_fail_log);
}

/* --- Multi-Band Harmonic Baby-Cry Classifier (8 kHz, 32 ms Frames) --- */

static void reset_detector_state(void) {
    noise_floor_rms = 180.0f;
    calib_frames = 0;
    calib_sum = 0.0f;
    cry_score = 0;
    active_alert = false;
}

static void process_mono_frame(const float *centered, float energy, bool is_synthetic) {
    uint16_t zero_crossings = 0;
    for (uint16_t i = 1; i < CRY_FRAME_LEN; i++) {
        if ((centered[i - 1U] >= 0.0f && centered[i] < 0.0f) ||
            (centered[i - 1U] < 0.0f && centered[i] >= 0.0f)) {
            zero_crossings++;
        }
    }

    float lp_sub_prev = 0.0f;
    float hp_cry_prev = 0.0f;
    float bp_cry_prev = 0.0f;

    float sub_energy = 0.0f;
    float cry_energy = 0.0f;
    float hi_energy  = 0.0f;

    for (uint16_t i = 0; i < CRY_FRAME_LEN; i++) {
        float x = centered[i];
        float x_diff = (i > 0U) ? (x - centered[i - 1U]) : 0.0f;

        /* ~332 Hz low-pass (sub-cry rumble) */
        float lp_sub = lp_sub_prev + 0.230f * (x - lp_sub_prev);
        lp_sub_prev = lp_sub;

        /* ~336-1765 Hz band-pass (cry fundamental + key harmonics) */
        float hp_cry = 0.768f * (hp_cry_prev + x_diff);
        float bp_cry = bp_cry_prev + 0.750f * (hp_cry - bp_cry_prev);
        hp_cry_prev = hp_cry;
        bp_cry_prev = bp_cry;

        float hi = hp_cry - bp_cry;

        sub_energy += lp_sub * lp_sub;
        cry_energy += bp_cry * bp_cry;
        hi_energy  += hi * hi;
    }

    float rms = sqrtf(energy / (float)CRY_FRAME_LEN);
    float dbfs = 20.0f * log10f((rms / 32768.0f) + 1e-6f);
    float zcr_hz = ((float)zero_crossings * (float)CRY_SAMPLE_RATE_HZ) /
                   (2.0f * (float)CRY_FRAME_LEN);
    float band_ratio = (energy > 1.0f) ? (cry_energy / energy) : 0.0f;
    if (band_ratio > 1.0f) band_ratio = 1.0f;

    bool band_ok = (band_ratio >= CRY_BAND_MIN);
    bool zcr_ok  = (zcr_hz >= CRY_ZCR_MIN_HZ) && (zcr_hz <= CRY_ZCR_MAX_HZ);

    /* Asymmetric noise floor: drop briskly in silence, freeze during cries */
    if (!is_synthetic) {
        bool cry_in_progress = active_alert || (cry_score >= 10U);
        if (calib_frames < 20U) {
            calib_sum += rms;
            calib_frames++;
            noise_floor_rms = calib_sum / (float)calib_frames;
            if (noise_floor_rms < 40.0f) noise_floor_rms = 40.0f;
            if (noise_floor_rms > 1500.0f) noise_floor_rms = 1500.0f;
        } else if (rms < noise_floor_rms) {
            noise_floor_rms = (0.90f * noise_floor_rms) + (0.10f * rms);
            if (noise_floor_rms < 40.0f) noise_floor_rms = 40.0f;
        } else if (!cry_in_progress && !band_ok && (rms < noise_floor_rms * 1.4f)) {
            noise_floor_rms = (0.996f * noise_floor_rms) + (0.004f * rms);
        } else if (!cry_in_progress) {
            /* Ultra-slow drift so floor stays frozen over multi-second cry bursts */
            noise_floor_rms = (0.9995f * noise_floor_rms) + (0.0005f * rms);
        }
    }

    float floor_ref = (noise_floor_rms > 40.0f) ? noise_floor_rms : 40.0f;
    float snr = rms / floor_ref;

    bool loud_ok     = (rms >= CRY_ABS_RMS_FLOOR) && (snr >= CRY_SNR_MIN);
    bool spectral_ok = (cry_energy > (sub_energy * 1.1f)) && (cry_energy > (hi_energy * 1.1f));

    uint8_t frame_pts = 0;
    if (loud_ok && band_ok && zcr_ok && spectral_ok) {
        frame_pts = 5U;
        if (band_ratio >= CRY_BAND_STRONG) frame_pts += 2U;
        if (snr >= CRY_SNR_STRONG)         frame_pts += 2U;
    }

    if (frame_pts >= 5U) {
        uint16_t next = (uint16_t)cry_score + frame_pts;
        cry_score = (next > 100U) ? 100U : (uint8_t)next;
    } else if (cry_score > 0U) {
        uint8_t decay = (loud_ok && zcr_ok) ? 1U : 2U;
        cry_score = (cry_score > decay) ? (uint8_t)(cry_score - decay) : 0U;
    }

    int snr_x10 = (int)(snr * 10.0f);
    if (snr_x10 > 99) snr_x10 = 99;
    snprintf(codec_pin_info, sizeof(codec_pin_info), "M%u:F%d:S%d.%d:Z%d",
             (unsigned int)(active_mode_idx + 1U), (int)floor_ref,
             snr_x10 / 10, snr_x10 % 10, zcr_ok ? 1 : 0);

    if (!active_alert && cry_score >= CRY_SCORE_TRIGGER) {
        active_alert = true;
        printf("\r\n>>> [ALERT] BABY CRY DETECTED! %s(RMS=%d Floor=%d SNR=%d.%dx ZCR=%dHz Band=%d%% Score=%u) <<<\r\n",
               is_synthetic ? "[SYNTH-TEST] " : "",
               (int)rms, (int)floor_ref, snr_x10 / 10, snr_x10 % 10,
               (int)zcr_hz, (int)(band_ratio * 100.0f), (unsigned int)cry_score);
    } else if (active_alert && cry_score <= CRY_SCORE_CLEAR) {
        active_alert = false;
        printf("\r\n>>> [INFO] Baby cry subsided (score=%u) <<<\r\n", (unsigned int)cry_score);
    }

    if (!is_synthetic) {
        if (rms < 1.0f) {
            stuck_frame_counter++;
            if (stuck_frame_counter >= 312U) {
                stuck_frame_counter = 0;
                print_hardware_diagnostic();
            }
        } else {
            stuck_frame_counter = 0;
        }
    }

    taskENTER_CRITICAL();
    latest_telemetry.rms = rms;
    latest_telemetry.dbfs = dbfs;
    latest_telemetry.zcr_hz = zcr_hz;
    latest_telemetry.cry_band_ratio = band_ratio;
    latest_telemetry.cry_score = cry_score;
    latest_telemetry.codec_ok = es8388_ready;
    latest_telemetry.cry_detected = active_alert;
    taskEXIT_CRITICAL();
}

static void process_i2s_frame(const uint16_t *stereo_raw) {
    static float left_buf[CRY_FRAME_LEN];
    static float right_buf[CRY_FRAME_LEN];
    static float centered[CRY_FRAME_LEN];

    float sum_l = 0.0f, sum_r = 0.0f;
    int16_t peak_l = 0, peak_r = 0;
    int32_t max_abs_l = -1, max_abs_r = -1;

    for (uint16_t i = 0; i < CRY_FRAME_LEN; i++) {
        uint16_t base = i * 4U;
        float l = 0.5f * ((float)(int16_t)stereo_raw[base] + (float)(int16_t)stereo_raw[base + 2U]);
        float r = 0.5f * ((float)(int16_t)stereo_raw[base + 1U] + (float)(int16_t)stereo_raw[base + 3U]);
        left_buf[i] = l;
        right_buf[i] = r;
        sum_l += l;
        sum_r += r;

        int16_t il = (int16_t)l;
        int16_t ir = (int16_t)r;
        int32_t al = (il < 0) ? -(int32_t)il : (int32_t)il;
        int32_t ar = (ir < 0) ? -(int32_t)ir : (int32_t)ir;
        if (al > max_abs_l) { max_abs_l = al; peak_l = il; }
        if (ar > max_abs_r) { max_abs_r = ar; peak_r = ir; }
    }
    debug_raw_l = peak_l;
    debug_raw_r = peak_r;

    float mean_l = sum_l / (float)CRY_FRAME_LEN;
    float mean_r = sum_r / (float)CRY_FRAME_LEN;

    float energy_l = 0.0f, energy_r = 0.0f;
    for (uint16_t i = 0; i < CRY_FRAME_LEN; i++) {
        float dl = left_buf[i] - mean_l;
        float dr = right_buf[i] - mean_r;
        energy_l += dl * dl;
        energy_r += dr * dr;
    }

    const float *active_buf = (energy_l >= energy_r) ? left_buf : right_buf;
    float active_mean = (energy_l >= energy_r) ? mean_l : mean_r;
    float energy = (energy_l >= energy_r) ? energy_l : energy_r;

    for (uint16_t i = 0; i < CRY_FRAME_LEN; i++) {
        centered[i] = active_buf[i] - active_mean;
    }

    process_mono_frame(centered, energy, false);
}

static void run_synthetic_cry_test(void) {
    static float synth[CRY_FRAME_LEN];
    printf("\r\n[AUDIO SELF-TEST] Synthetic cry test (520Hz + 1560Hz)...\r\n");
    for (int f = 0; f < 10; f++) {
        float energy = 0.0f;
        for (uint16_t i = 0; i < CRY_FRAME_LEN; i++) {
            float t = (float)(f * CRY_FRAME_LEN + i) / (float)CRY_SAMPLE_RATE_HZ;
            float s = 4500.0f * sinf(2.0f * (float)M_PI * 520.0f * t) +
                      3000.0f * sinf(2.0f * (float)M_PI * 1560.0f * t);
            synth[i] = s;
            energy += s * s;
        }
        process_mono_frame(synth, energy, true);
    }
    cry_score = 0;
    active_alert = false;
}

static void check_serial_commands(void) {
    if (!es8388_ready) return;
    if (USART1->SR & USART_SR_RXNE) {
        char ch = (char)(USART1->DR & 0xFFU);
        if (ch == 't' || ch == 'T') {
            run_synthetic_cry_test();
        } else if (ch == 'd' || ch == 'D') {
            print_hardware_diagnostic();
        } else if (ch == 'r' || ch == 'R') {
            reset_detector_state();
            printf("\r\n>>> [AUDIO] Recalibrating noise floor <<<\r\n");
        } else if (ch == 'a' || ch == 'A') {
            apply_alc_mode(!alc_enabled);
            reset_detector_state();
            printf("\r\n>>> [AUDIO] ALC=%s <<<\r\n", alc_enabled ? "ON" : "OFF");
        } else if (ch == '1') {
            current_0a = 0x00U;
            es8388_write_reg(codec_addr, 0x0A, current_0a);
            reset_detector_state();
        } else if (ch == '2') {
            current_0a = 0x50U;
            es8388_write_reg(codec_addr, 0x0A, current_0a);
            reset_detector_state();
        }
    }
}

/* --- STM32F407 I2S3 + I2S3ext Full-Duplex DMA Hardware Setup --- */

void HAL_I2S_MspInit(I2S_HandleTypeDef *hi2s) {
    if (hi2s->Instance == SPI3) {
        uint32_t pllm = (RCC->PLLCFGR & RCC_PLLCFGR_PLLM_Msk);
        bool src_hse = ((RCC->PLLCFGR & RCC_PLLCFGR_PLLSRC_HSE) != 0U);
        uint32_t plli2sn = src_hse ? (32U * pllm) : (16U * pllm);
        if (plli2sn < 128U) plli2sn = 128U;
        if (plli2sn > 384U) plli2sn = 256U;

        RCC_PeriphCLKInitTypeDef pclk = {0};
        pclk.PeriphClockSelection = RCC_PERIPHCLK_I2S;
        pclk.PLLI2S.PLLI2SN = plli2sn;
        pclk.PLLI2S.PLLI2SR = 5;
        HAL_RCCEx_PeriphCLKConfig(&pclk);

        __HAL_RCC_SPI3_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_RCC_GPIOC_CLK_ENABLE();
        __HAL_RCC_DMA1_CLK_ENABLE();

        HAL_GPIO_DeInit(GPIOB, GPIO_PIN_4);
        HAL_GPIO_DeInit(GPIOC, GPIO_PIN_11);

        GPIO_InitTypeDef gpio = {0};
        gpio.Mode = GPIO_MODE_AF_PP;
        gpio.Pull = GPIO_NOPULL;
        gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;

        gpio.Pin = GPIO_PIN_15;
        gpio.Alternate = GPIO_AF6_SPI3;
        HAL_GPIO_Init(GPIOA, &gpio);

        gpio.Pin = GPIO_PIN_3 | GPIO_PIN_5;
        gpio.Alternate = GPIO_AF6_SPI3;
        HAL_GPIO_Init(GPIOB, &gpio);

        gpio.Pin = GPIO_PIN_7;
        gpio.Alternate = GPIO_AF6_SPI3;
        HAL_GPIO_Init(GPIOC, &gpio);

        if (active_use_pc11) {
            gpio.Pin = GPIO_PIN_11;
            gpio.Alternate = GPIO_AF5_I2S3ext;
            HAL_GPIO_Init(GPIOC, &gpio);
        } else {
            gpio.Pin = GPIO_PIN_4;
            gpio.Alternate = GPIO_AF7_I2S3ext;
            HAL_GPIO_Init(GPIOB, &gpio);
        }

        hdma_i2s3_tx.Instance = DMA1_Stream5;
        hdma_i2s3_tx.Init.Channel = DMA_CHANNEL_0;
        hdma_i2s3_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
        hdma_i2s3_tx.Init.PeriphInc = DMA_PINC_DISABLE;
        hdma_i2s3_tx.Init.MemInc = DMA_MINC_ENABLE;
        hdma_i2s3_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
        hdma_i2s3_tx.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
        hdma_i2s3_tx.Init.Mode = DMA_CIRCULAR;
        hdma_i2s3_tx.Init.Priority = DMA_PRIORITY_LOW;
        hdma_i2s3_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
        HAL_DMA_Init(&hdma_i2s3_tx);
        __HAL_LINKDMA(hi2s, hdmatx, hdma_i2s3_tx);

        hdma_i2s3_rx.Instance = DMA1_Stream0;
        hdma_i2s3_rx.Init.Channel = DMA_CHANNEL_3;
        hdma_i2s3_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
        hdma_i2s3_rx.Init.PeriphInc = DMA_PINC_DISABLE;
        hdma_i2s3_rx.Init.MemInc = DMA_MINC_ENABLE;
        hdma_i2s3_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
        hdma_i2s3_rx.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
        hdma_i2s3_rx.Init.Mode = DMA_CIRCULAR;
        hdma_i2s3_rx.Init.Priority = DMA_PRIORITY_HIGH;
        hdma_i2s3_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
        HAL_DMA_Init(&hdma_i2s3_rx);
        __HAL_LINKDMA(hi2s, hdmarx, hdma_i2s3_rx);

        HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 6, 0);
        HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
        HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 6, 0);
        HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
    }
}

void DMA1_Stream0_IRQHandler(void) {
    HAL_DMA_IRQHandler(&hdma_i2s3_rx);
}

void DMA1_Stream5_IRQHandler(void) {
    HAL_DMA_IRQHandler(&hdma_i2s3_tx);
}

void HAL_I2SEx_TxRxHalfCpltCallback(I2S_HandleTypeDef *hi2s) {
    if (hi2s->Instance == SPI3) {
        dma_isr_count++;
        if (cry_task_handle != NULL) {
            BaseType_t woken = pdFALSE;
            xTaskNotifyFromISR(cry_task_handle, DMA_HALF0_FLAG, eSetBits, &woken);
            portYIELD_FROM_ISR(woken);
        }
    }
}

void HAL_I2SEx_TxRxCpltCallback(I2S_HandleTypeDef *hi2s) {
    if (hi2s->Instance == SPI3) {
        dma_isr_count++;
        if (cry_task_handle != NULL) {
            BaseType_t woken = pdFALSE;
            xTaskNotifyFromISR(cry_task_handle, DMA_HALF1_FLAG, eSetBits, &woken);
            portYIELD_FROM_ISR(woken);
        }
    }
}

static void start_i2s3_candidate(const AudioHwCandidate_t *cand) {
    if (hi2s3.Instance == SPI3) {
        HAL_I2S_DMAStop(&hi2s3);
        HAL_I2S_DeInit(&hi2s3);
    }
    memset(i2s_rx_buf, 0, sizeof(i2s_rx_buf));
    active_use_pc11 = cand->use_pc11;

    hi2s3.Instance = SPI3;
    hi2s3.Init.Mode = I2S_MODE_MASTER_TX;
    hi2s3.Init.Standard = I2S_STANDARD_PHILIPS;
    hi2s3.Init.DataFormat = cand->data_format;
    hi2s3.Init.MCLKOutput = I2S_MCLKOUTPUT_ENABLE;
    hi2s3.Init.AudioFreq = I2S_AUDIOFREQ_16K;
    hi2s3.Init.CPOL = I2S_CPOL_LOW;
    hi2s3.Init.ClockSource = I2S_CLOCK_PLL;
    hi2s3.Init.FullDuplexMode = I2S_FULLDUPLEXMODE_ENABLE;
    HAL_I2S_Init(&hi2s3);
    HAL_I2SEx_TransmitReceive_DMA(&hi2s3, i2s_tx_buf, i2s_rx_buf, CRY_FRAME_LEN * 8U);
}

static bool probe_live_pcm(int16_t *out_min, int16_t *out_max) {
    uint32_t start_cnt = dma_isr_count;
    vTaskDelay(pdMS_TO_TICKS(160));
    uint32_t isrs = dma_isr_count - start_cnt;

    int16_t mn = 32767;
    int16_t mx = -32768;
    for (uint32_t i = 0; i < (CRY_FRAME_LEN * 8U); i++) {
        int16_t v = (int16_t)i2s_rx_buf[i];
        if (v < mn) mn = v;
        if (v > mx) mx = v;
    }
    if (out_min) *out_min = mn;
    if (out_max) *out_max = mx;
    return (isrs >= 2U) && (mx > mn) && !((mn == -1 && mx == -1) || (mn == 0 && mx == 0));
}

static bool lock_es8388_hardware(void) {
    int16_t pcm_min = 0, pcm_max = 0;
    uint8_t num_cands = (uint8_t)(sizeof(kHwCandidates) / sizeof(kHwCandidates[0]));
    const uint8_t inputs[2] = { 0x00U, 0x50U };

    for (uint8_t idx = 0; idx < num_cands; idx++) {
        active_mode_idx = idx;
        start_i2s3_candidate(&kHwCandidates[idx]);
        vTaskDelay(pdMS_TO_TICKS(25));

        es8388_ready = init_es8388_codec(kHwCandidates[idx].reg_00,
                                         kHwCandidates[idx].reg_2b,
                                         0x00U,
                                         false);
        if (!es8388_ready) return false;

        int32_t best_span = -1;
        uint8_t best_in = 0x00U;
        int16_t best_mn = 0, best_mx = 0;

        for (uint8_t k = 0; k < 2U; k++) {
            es8388_write_reg(codec_addr, 0x0A, inputs[k]);
            if (probe_live_pcm(&pcm_min, &pcm_max)) {
                int32_t span = (int32_t)pcm_max - (int32_t)pcm_min;
                if (span > best_span) {
                    best_span = span;
                    best_in = inputs[k];
                    best_mn = pcm_min;
                    best_mx = pcm_max;
                }
            }
        }

        if (best_span > 0) {
            current_0a = best_in;
            es8388_write_reg(codec_addr, 0x0A, current_0a);
            /* Default ALC OFF so quiet hiss isn't boosted and loud cries keep full SNR */
            apply_alc_mode(false);
            printf("\r\n[AUDIO AUTO-SOLVE] LOCKED on %s IN=0x%02X ALC=OFF (min=%d max=%d)\r\n",
                   kHwCandidates[idx].tag, current_0a, best_mn, best_mx);
            return true;
        }
    }

    active_mode_idx = 0;
    start_i2s3_candidate(&kHwCandidates[0]);
    vTaskDelay(pdMS_TO_TICKS(25));
    es8388_ready = init_es8388_codec(kHwCandidates[0].reg_00, kHwCandidates[0].reg_2b, 0x00U, false);
    return es8388_ready;
}

static void AudioCryTask(void *argument) {
    (void)argument;
    uint32_t notify_bits = 0;

    vTaskDelay(pdMS_TO_TICKS(900));

    es8388_ready = lock_es8388_hardware();
    print_hardware_diagnostic();
    reset_detector_state();
    latest_telemetry.codec_ok = es8388_ready;

    for (;;) {
        if (!es8388_ready) {
            taskENTER_CRITICAL();
            latest_telemetry.rms = 0.0f;
            latest_telemetry.dbfs = -120.0f;
            latest_telemetry.zcr_hz = 0.0f;
            latest_telemetry.cry_band_ratio = 0.0f;
            latest_telemetry.cry_score = 0U;
            latest_telemetry.codec_ok = false;
            latest_telemetry.cry_detected = false;
            taskEXIT_CRITICAL();

            vTaskDelay(pdMS_TO_TICKS(2000));
            es8388_ready = lock_es8388_hardware();
            if (es8388_ready) {
                print_hardware_diagnostic();
                reset_detector_state();
            }
            continue;
        }

        if (xTaskNotifyWait(0, 0xFFFFFFFFUL, &notify_bits, pdMS_TO_TICKS(500)) == pdTRUE) {
            check_serial_commands();
            if (notify_bits & DMA_HALF0_FLAG) {
                process_i2s_frame(&i2s_rx_buf[0]);
            }
            if (notify_bits & DMA_HALF1_FLAG) {
                process_i2s_frame(&i2s_rx_buf[CRY_FRAME_LEN * 4U]);
            }
        }
    }
}

void AudioCry_Init(void) {
    xTaskCreate(AudioCryTask, "AudioCry", 768, NULL, tskIDLE_PRIORITY + 3, &cry_task_handle);
}

void AudioCry_GetTelemetry(CryTelemetry_t *out) {
    if (!out) return;
    taskENTER_CRITICAL();
    *out = latest_telemetry;
    taskEXIT_CRITICAL();
}

const char *AudioCry_GetDebugInfo(int16_t *out_l, int16_t *out_r) {
    if (out_l) *out_l = debug_raw_l;
    if (out_r) *out_r = debug_raw_r;
    return codec_pin_info;
}