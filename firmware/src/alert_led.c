#include "alert_led.h"
#include "alert_manager.h"
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

/* RT-Spark onboard Red LED (LED_R = PF12, active-low) */
#define ALERT_LED_PORT      GPIOF
#define ALERT_LED_PIN       GPIO_PIN_12
#define ALERT_LED_ON        GPIO_PIN_RESET
#define ALERT_LED_OFF       GPIO_PIN_SET

#define PRE_ALERT_SCORE     20U

static volatile bool cry_visual_active = false;

static void AlertLedTask(void *argument) {
    (void)argument;
    AlertSnapshot_t snap = {0};
    uint8_t phase = 0;

    /* 250 ms boot lamp check */
    HAL_GPIO_WritePin(ALERT_LED_PORT, ALERT_LED_PIN, ALERT_LED_ON);
    vTaskDelay(pdMS_TO_TICKS(250));
    HAL_GPIO_WritePin(ALERT_LED_PORT, ALERT_LED_PIN, ALERT_LED_OFF);

    for (;;) {
        AlertMgr_GetSnapshot(&snap);
        cry_visual_active = (snap.level != ALERT_LVL_NONE);

        if (snap.level == ALERT_LVL_CRITICAL) {
            /* Fast urgent strobe (80 ms ON / 80 ms OFF) */
            bool on = ((phase & 1U) == 0U);
            HAL_GPIO_WritePin(ALERT_LED_PORT, ALERT_LED_PIN,
                              on ? ALERT_LED_ON : ALERT_LED_OFF);
            phase++;
            vTaskDelay(pdMS_TO_TICKS(80));
        } else if (snap.level == ALERT_LVL_WARNING) {
            /* Medium warning blink (200 ms ON / 200 ms OFF) */
            bool on = ((phase & 1U) == 0U);
            HAL_GPIO_WritePin(ALERT_LED_PORT, ALERT_LED_PIN,
                              on ? ALERT_LED_ON : ALERT_LED_OFF);
            phase++;
            vTaskDelay(pdMS_TO_TICKS(200));
        } else if (snap.cry_score >= PRE_ALERT_SCORE) {
            /* Brief pre-alert pulse while cry score builds */
            bool on = ((phase % 5U) == 0U);
            HAL_GPIO_WritePin(ALERT_LED_PORT, ALERT_LED_PIN,
                              on ? ALERT_LED_ON : ALERT_LED_OFF);
            phase++;
            vTaskDelay(pdMS_TO_TICKS(100));
        } else {
            HAL_GPIO_WritePin(ALERT_LED_PORT, ALERT_LED_PIN, ALERT_LED_OFF);
            phase = 0;
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

void AlertLed_Init(void) {
    __HAL_RCC_GPIOF_CLK_ENABLE();
    HAL_GPIO_WritePin(ALERT_LED_PORT, ALERT_LED_PIN, ALERT_LED_OFF);

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = ALERT_LED_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(ALERT_LED_PORT, &gpio);

    xTaskCreate(AlertLedTask, "AlertLed", 256, NULL, tskIDLE_PRIORITY + 1, NULL);
}

bool AlertLed_IsCryActive(void) {
    return cry_visual_active;
}