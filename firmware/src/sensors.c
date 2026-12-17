#include "sensors.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include <stdio.h>

typedef struct {
    GPIO_TypeDef *port;
    uint16_t scl_pin;
    uint16_t sda_pin;
} SoftI2C_Bus_t;

static const SoftI2C_Bus_t bus1 = { I2C_BUS1_PORT, I2C_BUS1_SCL_PIN, I2C_BUS1_SDA_PIN };
static SoftI2C_Bus_t bus2 = { I2C_BUS2_PORT, I2C_BUS2_SCL_PIN, I2C_BUS2_SDA_PIN };
static uint8_t icm_addr = ICM20608_ADDR;
static SemaphoreHandle_t pf_i2c_mutex = NULL;

void SharedI2C_Lock(void) {
    if (pf_i2c_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        xSemaphoreTakeRecursive(pf_i2c_mutex, portMAX_DELAY);
    }
}

void SharedI2C_Unlock(void) {
    if (pf_i2c_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        xSemaphoreGiveRecursive(pf_i2c_mutex);
    }
}

static void i2c_delay(void) {
    for (volatile uint32_t i = 0; i < 160; i++) {
        __NOP();
    }
}

static void scl_high(const SoftI2C_Bus_t *b) { HAL_GPIO_WritePin(b->port, b->scl_pin, GPIO_PIN_SET); }
static void scl_low(const SoftI2C_Bus_t *b)  { HAL_GPIO_WritePin(b->port, b->scl_pin, GPIO_PIN_RESET); }
static void sda_high(const SoftI2C_Bus_t *b) { HAL_GPIO_WritePin(b->port, b->sda_pin, GPIO_PIN_SET); }
static void sda_low(const SoftI2C_Bus_t *b)  { HAL_GPIO_WritePin(b->port, b->sda_pin, GPIO_PIN_RESET); }
static uint8_t sda_read(const SoftI2C_Bus_t *b) {
    return (HAL_GPIO_ReadPin(b->port, b->sda_pin) == GPIO_PIN_SET) ? 1U : 0U;
}

static void i2c_recover_bus(const SoftI2C_Bus_t *b) {
    sda_high(b);
    for (uint8_t i = 0; i < 9U; i++) {
        if (sda_read(b)) break;
        scl_low(b);  i2c_delay();
        scl_high(b); i2c_delay();
    }
    sda_low(b);  i2c_delay();
    scl_high(b); i2c_delay();
    sda_high(b); i2c_delay();
}

static void i2c_start(const SoftI2C_Bus_t *b) {
    sda_high(b); scl_high(b); i2c_delay();
    sda_low(b);  i2c_delay();
    scl_low(b);  i2c_delay();
}

static void i2c_stop(const SoftI2C_Bus_t *b) {
    sda_low(b);  scl_low(b); i2c_delay();
    scl_high(b); i2c_delay();
    sda_high(b); i2c_delay();
}

static bool i2c_write_byte(const SoftI2C_Bus_t *b, uint8_t byte) {
    for (uint8_t i = 0; i < 8; i++) {
        if (byte & 0x80U) sda_high(b); else sda_low(b);
        i2c_delay();
        scl_high(b); i2c_delay();
        scl_low(b);
        byte <<= 1;
    }
    sda_high(b);
    i2c_delay();
    scl_high(b); i2c_delay();
    bool ack = (sda_read(b) == 0U);
    scl_low(b); i2c_delay();
    return ack;
}

static uint8_t i2c_read_byte(const SoftI2C_Bus_t *b, bool send_ack) {
    uint8_t val = 0;
    sda_high(b);
    for (uint8_t i = 0; i < 8; i++) {
        val <<= 1;
        scl_high(b); i2c_delay();
        if (sda_read(b)) val |= 1U;
        scl_low(b); i2c_delay();
    }
    if (send_ack) sda_low(b); else sda_high(b);
    i2c_delay();
    scl_high(b); i2c_delay();
    scl_low(b); sda_high(b); i2c_delay();
    return val;
}

static bool i2c_write_raw(const SoftI2C_Bus_t *b, uint8_t addr7, const uint8_t *buf, uint16_t len) {
    if (b->port == GPIOF) SharedI2C_Lock();
    i2c_recover_bus(b);
    i2c_start(b);
    if (!i2c_write_byte(b, (uint8_t)(addr7 << 1))) {
        i2c_stop(b);
        if (b->port == GPIOF) SharedI2C_Unlock();
        return false;
    }
    for (uint16_t i = 0; i < len; i++) {
        if (!i2c_write_byte(b, buf[i])) {
            i2c_stop(b);
            if (b->port == GPIOF) SharedI2C_Unlock();
            return false;
        }
    }
    i2c_stop(b);
    if (b->port == GPIOF) SharedI2C_Unlock();
    return true;
}

static bool i2c_read_raw(const SoftI2C_Bus_t *b, uint8_t addr7, uint8_t *buf, uint16_t len) {
    if (b->port == GPIOF) SharedI2C_Lock();
    i2c_start(b);
    if (!i2c_write_byte(b, (uint8_t)((addr7 << 1) | 0x01U))) {
        i2c_stop(b);
        if (b->port == GPIOF) SharedI2C_Unlock();
        return false;
    }
    for (uint16_t i = 0; i < len; i++) {
        buf[i] = i2c_read_byte(b, i + 1 < len);
    }
    i2c_stop(b);
    if (b->port == GPIOF) SharedI2C_Unlock();
    return true;
}

static bool i2c_reg_write(const SoftI2C_Bus_t *b, uint8_t addr7, uint8_t reg, uint8_t val) {
    uint8_t pkt[2] = { reg, val };
    return i2c_write_raw(b, addr7, pkt, 2);
}

static bool i2c_reg_read(const SoftI2C_Bus_t *b, uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t len) {
    if (b->port == GPIOF) SharedI2C_Lock();
    bool ok = i2c_write_raw(b, addr7, &reg, 1) && i2c_read_raw(b, addr7, buf, len);
    if (b->port == GPIOF) SharedI2C_Unlock();
    return ok;
}

static void init_bus_gpio(const SoftI2C_Bus_t *b) {
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = b->scl_pin | b->sda_pin;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(b->port, &gpio);
    scl_high(b);
    sda_high(b);
    i2c_recover_bus(b);
}

static void scan_single_bus(const char *label, const SoftI2C_Bus_t *b) {
    if (b->port == GPIOF) SharedI2C_Lock();
    printf("[%s] Scanning I2C addresses:", label);
    uint8_t found = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        i2c_start(b);
        bool ack = i2c_write_byte(b, (uint8_t)(addr << 1));
        i2c_stop(b);
        if (ack) {
            printf(" 0x%02X", addr);
            found++;
        }
    }
    if (found == 0) printf(" none");
    printf("\r\n");
    if (b->port == GPIOF) SharedI2C_Unlock();
}

void Sensors_ScanAll(void) {
    scan_single_bus("I2C_BUS1", &bus1);
    scan_single_bus("I2C_BUS2", &bus2);
}

static bool probe_bus_for_sensors(const SoftI2C_Bus_t *b) {
    const uint8_t targets[3] = { AP3216C_ADDR, 0x68, 0x69 };
    init_bus_gpio(b);
    for (uint8_t i = 0; i < 3; i++) {
        i2c_start(b);
        bool ack = i2c_write_byte(b, (uint8_t)(targets[i] << 1));
        i2c_stop(b);
        if (ack) return true;
    }
    return false;
}

void Sensors_Init(void) {
    if (pf_i2c_mutex == NULL) {
        pf_i2c_mutex = xSemaphoreCreateRecursiveMutex();
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();

    init_bus_gpio(&bus1);

    const struct {
        const char *name;
        SoftI2C_Bus_t cfg;
    } candidates[] = {
        { "PF1/PF0",   { GPIOF, GPIO_PIN_1,  GPIO_PIN_0  } },
        { "PF0/PF1",   { GPIOF, GPIO_PIN_0,  GPIO_PIN_1  } },
        { "PC0/PC1",   { GPIOC, GPIO_PIN_0,  GPIO_PIN_1  } },
        { "PC1/PC0",   { GPIOC, GPIO_PIN_1,  GPIO_PIN_0  } },
        { "PB6/PB7",   { GPIOB, GPIO_PIN_6,  GPIO_PIN_7  } },
        { "PB10/PB11", { GPIOB, GPIO_PIN_10, GPIO_PIN_11 } },
        { "PB8/PB9",   { GPIOB, GPIO_PIN_8,  GPIO_PIN_9  } }
    };

    SharedI2C_Lock();
    bool bus2_found = false;
    for (uint8_t i = 0; i < (sizeof(candidates) / sizeof(candidates[0])); i++) {
        if (probe_bus_for_sensors(&candidates[i].cfg)) {
            bus2 = candidates[i].cfg;
            printf("[I2C_BUS2] Detected sensors on %s\r\n", candidates[i].name);
            bus2_found = true;
            break;
        }
    }
    if (!bus2_found) {
        init_bus_gpio(&bus2);
        printf("[I2C_BUS2] No sensor ACK on candidate pins\r\n");
    }
    SharedI2C_Unlock();
    vTaskDelay(pdMS_TO_TICKS(20));

    /* 1. AHT10 calibration init */
    uint8_t aht_init[3] = { 0xE1, 0x08, 0x00 };
    i2c_write_raw(&bus1, AHT10_ADDR, aht_init, 3);
    vTaskDelay(pdMS_TO_TICKS(15));

    /* 2. AP3216C soft-reset then enable ALS + PS + IR (0x03) */
    i2c_reg_write(&bus2, AP3216C_ADDR, 0x00, 0x04);
    vTaskDelay(pdMS_TO_TICKS(15));
    i2c_reg_write(&bus2, AP3216C_ADDR, 0x00, 0x03);

    /* 3. ICM20608 wake up and verify WHO_AM_I (0xAF) */
    uint8_t who = 0;
    if (!i2c_reg_read(&bus2, 0x68, 0x75, &who, 1) || who != 0xAF) {
        if (i2c_reg_read(&bus2, 0x69, 0x75, &who, 1) && who == 0xAF) {
            icm_addr = 0x69;
        }
    }
    printf("[Sensors] ICM20608 WHO_AM_I = 0x%02X (addr 0x%02X)\r\n", who, icm_addr);

    i2c_reg_write(&bus2, icm_addr, 0x6B, 0x80);
    vTaskDelay(pdMS_TO_TICKS(50));
    i2c_reg_write(&bus2, icm_addr, 0x6B, 0x01);
    i2c_reg_write(&bus2, icm_addr, 0x6C, 0x00);
    i2c_reg_write(&bus2, icm_addr, 0x1C, 0x00);
    i2c_reg_write(&bus2, icm_addr, 0x1B, 0x00);
    vTaskDelay(pdMS_TO_TICKS(50));
}

void Sensors_ReadAll(BabySensorData_t *out) {
    /* Read AHT10 */
    uint8_t trig[3] = { 0xAC, 0x33, 0x00 };
    uint8_t aht_buf[6] = {0};
    out->aht10_ok = false;
    if (i2c_write_raw(&bus1, AHT10_ADDR, trig, 3)) {
        vTaskDelay(pdMS_TO_TICKS(80));
        if (i2c_read_raw(&bus1, AHT10_ADDR, aht_buf, 6) && ((aht_buf[0] & 0x80U) == 0)) {
            uint32_t raw_h = ((uint32_t)aht_buf[1] << 12) | ((uint32_t)aht_buf[2] << 4) | (aht_buf[3] >> 4);
            uint32_t raw_t = (((uint32_t)aht_buf[3] & 0x0FU) << 16) | ((uint32_t)aht_buf[4] << 8) | aht_buf[5];
            out->humidity_pct = (raw_h * 100.0f) / 1048576.0f;
            out->temp_c = ((raw_t * 200.0f) / 1048576.0f) - 50.0f;
            out->aht10_ok = true;
        }
    }

    /* Read AP3216C */
    uint8_t ap_buf[4] = {0};
    out->ap3216c_ok = false;
    if (i2c_reg_read(&bus2, AP3216C_ADDR, 0x0C, ap_buf, 4)) {
        uint16_t als_raw = ((uint16_t)ap_buf[1] << 8) | ap_buf[0];
        out->lux = als_raw * 0.35f;
        out->proximity = (((uint16_t)(ap_buf[3] & 0x3FU)) << 4) | (ap_buf[2] & 0x0FU);
        out->ap3216c_ok = true;
    }

    /* Read ICM20608 (14-byte burst from 0x3B) */
    uint8_t imu_buf[14] = {0};
    out->icm20608_ok = false;
    if (i2c_reg_read(&bus2, icm_addr, 0x3B, imu_buf, 14)) {
        int16_t ax = (int16_t)((imu_buf[0] << 8) | imu_buf[1]);
        int16_t ay = (int16_t)((imu_buf[2] << 8) | imu_buf[3]);
        int16_t az = (int16_t)((imu_buf[4] << 8) | imu_buf[5]);
        int16_t gx = (int16_t)((imu_buf[8] << 8) | imu_buf[9]);
        int16_t gy = (int16_t)((imu_buf[10] << 8) | imu_buf[11]);
        int16_t gz = (int16_t)((imu_buf[12] << 8) | imu_buf[13]);

        out->accel_g[0] = ax / 16384.0f;
        out->accel_g[1] = ay / 16384.0f;
        out->accel_g[2] = az / 16384.0f;
        out->gyro_dps[0] = gx / 131.0f;
        out->gyro_dps[1] = gy / 131.0f;
        out->gyro_dps[2] = gz / 131.0f;
        out->icm20608_ok = true;
    }
}   