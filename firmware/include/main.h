#ifndef __MAIN_H
#define __MAIN_H

#include "stm32f4xx_hal.h"

/* RT-Spark Onboard User LEDs (active-low on standard RT-Spark) */
#define LED_RED_PIN         GPIO_PIN_11
#define LED_RED_PORT        GPIOF
#define LED_BLUE_PIN        GPIO_PIN_12
#define LED_BLUE_PORT       GPIOF

/* RT-Spark Debug Serial Port (USART1 -> USB-UART bridge) */
#define DEBUG_UART          USART1
#define DEBUG_UART_TX_PIN   GPIO_PIN_9
#define DEBUG_UART_RX_PIN   GPIO_PIN_10
#define DEBUG_UART_PORT     GPIOA

void Error_Handler(void);

#endif /* __MAIN_H */
