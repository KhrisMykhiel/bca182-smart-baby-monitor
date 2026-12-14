#ifndef SENSORS_H
#define SENSORS_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* Update these pin macros if your board revision differs */
#define I2C_BUS1_PORT       GPIOE
#define I2C_BUS1_SCL_PIN    GPIO_PIN_0
#define I2C_BUS1_SDA_PIN    GPIO_PIN_1

#define I2C_BUS2_PORT       GPIOC
#define I2C_BUS2_SCL_PIN    GPIO_PIN_0
#define I2C_BUS2_SDA_PIN    GPIO_PIN_1

#define AHT10_ADDR          0x38
#define AP3216C_ADDR        0x1E
#define ICM20608_ADDR       0x68

typedef struct {
    float temp_c;
    float humidity_pct;
    float lux;
    uint16_t proximity;
    float accel_g[3];
    float gyro_dps[3];
    bool aht10_ok;
    bool ap3216c_ok;
    bool icm20608_ok;
} BabySensorData_t;

void Sensors_Init(void);
void Sensors_ScanAll(void);
void Sensors_ReadAll(BabySensorData_t *out);

#endif /* SENSORS_H */  