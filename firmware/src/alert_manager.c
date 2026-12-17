#include "alert_manager.h"
#include "audio_cry.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

/* Nursery thresholds in integer tenths of C (360 = 36.0C, 180 = 18.0C) */
#define TEMP_HIGH_C_X10         360
#define TEMP_LOW_C_X10          180
#define HUMIDITY_HIGH_PCT       82U
#define NIGHT_LUX_THRESHOLD     10U

/* IMU posture & shock thresholds (flat supine baseline: Az ~ +945 mg, |A|^2 ~ 1,000,000 mg^2) */
#define IMU_TILT_AZ_MG          450     /* > ~60 deg tilt off flat */
#define IMU_ROLLOVER_AZ_MG     -350     /* Inverted / face-down posture */
#define IMU_POSTURE_HOLD_TICKS  8U      /* 8 * 200 ms = 1.6 s debounce */
#define IMU_IMPACT_SQ_HIGH      2722500L /* (1650 mg)^2 sudden jolt */
#define IMU_IMPACT_SQ_LOW       122500L  /* (350 mg)^2 free-fall drop */
#define IMU_IMPACT_HOLD_TICKS   15U     /* Hold impact flag for 3.0 s */

static AlertSnapshot_t shared_snap = {0};
static uint8_t tilt_ticks = 0;
static uint8_t rollover_ticks = 0;
static uint8_t impact_hold = 0;

static void build_summary_text(uint8_t flags, bool night, char *buf, size_t len) {
    if (flags == ALERT_FLAG_NONE) {
        snprintf(buf, len, night ? "ALL OK (NIGHT)" : "ALL OK");
        return;
    }

    buf[0] = '\0';
    if (flags & ALERT_FLAG_CRY)      strncat(buf, night ? "NIGHT_CRY+" : "CRY+", len - strlen(buf) - 1U);
    if (flags & ALERT_FLAG_ROLLOVER) strncat(buf, "ROLLOVER+", len - strlen(buf) - 1U);
    if (flags & ALERT_FLAG_TILT)     strncat(buf, "TILT+",     len - strlen(buf) - 1U);
    if (flags & ALERT_FLAG_TEMP_HI)  strncat(buf, "TEMP_HI+",  len - strlen(buf) - 1U);
    if (flags & ALERT_FLAG_TEMP_LO)  strncat(buf, "TEMP_LO+",  len - strlen(buf) - 1U);
    if (flags & ALERT_FLAG_HUMID_HI) strncat(buf, "HUMID+",    len - strlen(buf) - 1U);
    if (flags & ALERT_FLAG_IMPACT)   strncat(buf, "JOLT+",     len - strlen(buf) - 1U);

    size_t n = strlen(buf);
    if (n > 0U && buf[n - 1U] == '+') {
        buf[n - 1U] = '\0';
    }
}

static void AlertManagerTask(void *argument) {
    (void)argument;
    CryTelemetry_t cry = {0};
    AlertLevel_t prev_level = ALERT_LVL_NONE;
    uint8_t prev_flags = ALERT_FLAG_NONE;

    /* Allow SensorTask to complete its initial AHT10/AP3216C/IMU read before evaluating */
    vTaskDelay(pdMS_TO_TICKS(1200));

    for (;;) {
        AudioCry_GetTelemetry(&cry);

        taskENTER_CRITICAL();
        AlertSnapshot_t s = shared_snap;
        taskEXIT_CRITICAL();

        s.cry_detected = cry.cry_detected;
        s.cry_score    = cry.cry_score;
        s.audio_rms    = cry.rms;
        s.audio_dbfs   = cry.dbfs;
        s.is_night_dark = s.light_ok && (s.lux < NIGHT_LUX_THRESHOLD);

        uint8_t flags = ALERT_FLAG_NONE;

        if (s.cry_detected) {
            flags |= ALERT_FLAG_CRY;
        }

        if (s.env_ok && s.temp_c_x10 > 10 && s.humidity_pct > 1U) {
            if (s.temp_c_x10 >= TEMP_HIGH_C_X10)     flags |= ALERT_FLAG_TEMP_HI;
            else if (s.temp_c_x10 <= TEMP_LOW_C_X10) flags |= ALERT_FLAG_TEMP_LO;
            if (s.humidity_pct >= HUMIDITY_HIGH_PCT) flags |= ALERT_FLAG_HUMID_HI;
        }

        if (s.imu_ok) {
            if (s.acc_z_mg <= IMU_ROLLOVER_AZ_MG) {
                if (rollover_ticks < 250U) rollover_ticks++;
            } else {
                rollover_ticks = 0;
            }

            if (s.acc_z_mg <= IMU_TILT_AZ_MG && s.acc_z_mg > IMU_ROLLOVER_AZ_MG) {
                if (tilt_ticks < 250U) tilt_ticks++;
            } else {
                tilt_ticks = 0;
            }

            int32_t mag_sq = (int32_t)s.acc_x_mg * (int32_t)s.acc_x_mg +
                             (int32_t)s.acc_y_mg * (int32_t)s.acc_y_mg +
                             (int32_t)s.acc_z_mg * (int32_t)s.acc_z_mg;
            if (mag_sq >= IMU_IMPACT_SQ_HIGH || mag_sq <= IMU_IMPACT_SQ_LOW) {
                impact_hold = IMU_IMPACT_HOLD_TICKS;
            } else if (impact_hold > 0U) {
                impact_hold--;
            }

            if (rollover_ticks >= IMU_POSTURE_HOLD_TICKS) flags |= ALERT_FLAG_ROLLOVER;
            if (tilt_ticks >= IMU_POSTURE_HOLD_TICKS)     flags |= ALERT_FLAG_TILT;
            if (impact_hold > 0U)                         flags |= ALERT_FLAG_IMPACT;
        }

        /* Multi-sensor fusion escalation rules */
        AlertLevel_t lvl = ALERT_LVL_NONE;
        if (flags != ALERT_FLAG_NONE) {
            lvl = ALERT_LVL_WARNING;
        }
        bool thermal_or_posture = (flags & (ALERT_FLAG_TEMP_HI | ALERT_FLAG_TEMP_LO |
                                            ALERT_FLAG_TILT | ALERT_FLAG_ROLLOVER |
                                            ALERT_FLAG_IMPACT)) != 0U;
        if ((flags & ALERT_FLAG_ROLLOVER) ||
            ((flags & ALERT_FLAG_CRY) && thermal_or_posture)) {
            lvl = ALERT_LVL_CRITICAL;
        }

        s.flags = flags;
        s.level = lvl;
        build_summary_text(flags, s.is_night_dark, s.summary, sizeof(s.summary));

        taskENTER_CRITICAL();
        shared_snap = s;
        taskEXIT_CRITICAL();

        if (lvl != prev_level || flags != prev_flags) {
            const char *lvl_str = (lvl == ALERT_LVL_CRITICAL) ? "CRITICAL" :
                                  (lvl == ALERT_LVL_WARNING)  ? "WARNING"  : "NORMAL";
            int16_t t_abs = (s.temp_c_x10 < 0) ? (int16_t)(-s.temp_c_x10) : s.temp_c_x10;
            printf("\r\n>>> [UNIFIED ALERT: %s] %s (T=%s%d.%dC RH=%u%% Lux=%u Az=%dmg Score=%u) <<<\r\n",
                   lvl_str, s.summary,
                   (s.temp_c_x10 < 0) ? "-" : "",
                   (int)(t_abs / 10), (int)(t_abs % 10),
                   (unsigned int)s.humidity_pct,
                   (unsigned int)s.lux, (int)s.acc_z_mg, (unsigned int)s.cry_score);
            prev_level = lvl;
            prev_flags = flags;
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void AlertMgr_Init(void) {
    memset(&shared_snap, 0, sizeof(shared_snap));
    strcpy(shared_snap.summary, "BOOTING");
    xTaskCreate(AlertManagerTask, "AlertMgr", 384, NULL, tskIDLE_PRIORITY + 2, NULL);
}

void AlertMgr_UpdateEnv(bool ok, int16_t temp_c_x10, uint8_t humidity_pct) {
    taskENTER_CRITICAL();
    shared_snap.env_ok = ok;
    shared_snap.temp_c_x10 = temp_c_x10;
    shared_snap.humidity_pct = humidity_pct;
    taskEXIT_CRITICAL();
}

void AlertMgr_UpdateLight(bool ok, uint16_t lux, uint16_t proximity) {
    taskENTER_CRITICAL();
    shared_snap.light_ok = ok;
    shared_snap.lux = lux;
    shared_snap.proximity = proximity;
    taskEXIT_CRITICAL();
}

void AlertMgr_UpdateImu(bool ok, int16_t ax_mg, int16_t ay_mg, int16_t az_mg) {
    taskENTER_CRITICAL();
    shared_snap.imu_ok = ok;
    shared_snap.acc_x_mg = ax_mg;
    shared_snap.acc_y_mg = ay_mg;
    shared_snap.acc_z_mg = az_mg;
    taskEXIT_CRITICAL();
}

void AlertMgr_GetSnapshot(AlertSnapshot_t *out) {
    if (!out) return;
    taskENTER_CRITICAL();
    *out = shared_snap;
    taskEXIT_CRITICAL();
}