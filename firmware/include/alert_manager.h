#ifndef ALERT_MANAGER_H
#define ALERT_MANAGER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    ALERT_LVL_NONE     = 0,
    ALERT_LVL_WARNING  = 1,
    ALERT_LVL_CRITICAL = 2
} AlertLevel_t;

enum {
    ALERT_FLAG_NONE     = 0x00U,
    ALERT_FLAG_CRY      = 0x01U,
    ALERT_FLAG_TEMP_HI  = 0x02U,
    ALERT_FLAG_TEMP_LO  = 0x04U,
    ALERT_FLAG_HUMID_HI = 0x08U,
    ALERT_FLAG_TILT     = 0x10U,
    ALERT_FLAG_ROLLOVER = 0x20U,
    ALERT_FLAG_IMPACT   = 0x40U
};

typedef struct {
    AlertLevel_t level;
    uint8_t flags;
    bool is_night_dark;

    /* Latest cached vitals for LCD & Wi-Fi telemetry */
    bool env_ok;
    int16_t temp_c_x10;     /* e.g. 331 = 33.1 C */
    uint8_t humidity_pct;   /* e.g. 74  = 74 % */

    bool light_ok;
    uint16_t lux;
    uint16_t proximity;

    bool imu_ok;
    int16_t acc_x_mg;
    int16_t acc_y_mg;
    int16_t acc_z_mg;

    bool cry_detected;
    uint8_t cry_score;
    float audio_rms;
    float audio_dbfs;

    char summary[48];
} AlertSnapshot_t;

void AlertMgr_Init(void);
void AlertMgr_UpdateEnv(bool ok, int16_t temp_c_x10, uint8_t humidity_pct);
void AlertMgr_UpdateLight(bool ok, uint16_t lux, uint16_t proximity);
void AlertMgr_UpdateImu(bool ok, int16_t ax_mg, int16_t ay_mg, int16_t az_mg);
void AlertMgr_GetSnapshot(AlertSnapshot_t *out);

#endif /* ALERT_MANAGER_H */