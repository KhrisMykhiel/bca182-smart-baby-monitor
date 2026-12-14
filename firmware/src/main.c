#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart1;

static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void vHeartbeatTask(void *pvParameters);

/* Redirect printf to USART1 */
int _write(int file, char *ptr, int len)
{
  (void)file;
  HAL_UART_Transmit(&huart1, (uint8_t *)ptr, (uint16_t)len, HAL_MAX_DELAY);
  return len;
}

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USART1_UART_Init();

  printf("\r\n========================================\r\n");
  printf("RT-Spark (STM32F407ZGT6) FreeRTOS Boot\r\n");
  printf("SYSCLK: %lu Hz | Free Heap: %u bytes\r\n",
         SystemCoreClock, (unsigned int)xPortGetFreeHeapSize());
  printf("========================================\r\n");

  BaseType_t status = xTaskCreate(
      vHeartbeatTask,
      "Heartbeat",
      256,
      NULL,
      tskIDLE_PRIORITY + 1,
      NULL);

  if (status != pdPASS)
  {
    printf("ERROR: Failed to create Heartbeat task!\r\n");
    Error_Handler();
  }

  vTaskStartScheduler();

  /* Should never reach here */
  while (1) {}
}

static void vHeartbeatTask(void *pvParameters)
{
  (void)pvParameters;
  uint32_t beat = 0;

  for (;;)
  {
    HAL_GPIO_TogglePin(LED_RED_PORT, LED_RED_PIN);
    beat++;

    UBaseType_t stack_hwm = uxTaskGetStackHighWaterMark(NULL);
    size_t free_heap = xPortGetFreeHeapSize();

    printf("[Tick %lu] Beat #%lu | Free Heap: %u B | Stack Margin: %lu words\r\n",
           (unsigned long)xTaskGetTickCount(),
           (unsigned long)beat,
           (unsigned int)free_heap,
           (unsigned long)stack_hwm);

    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

/* Configure 168 MHz SYSCLK from 8 MHz HSE crystal */
static void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();

  /* Default OFF (active-low LEDs -> set HIGH) */
  HAL_GPIO_WritePin(GPIOF, LED_RED_PIN | LED_BLUE_PIN, GPIO_PIN_SET);

  GPIO_InitStruct.Pin = LED_RED_PIN | LED_BLUE_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);
}

static void MX_USART1_UART_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  GPIO_InitStruct.Pin = DEBUG_UART_TX_PIN | DEBUG_UART_RX_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
  HAL_GPIO_Init(DEBUG_UART_PORT, &GPIO_InitStruct);

  huart1.Instance = DEBUG_UART;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  printf("FATAL: Stack overflow in task %s\r\n", pcTaskName);
  Error_Handler();
}

void vApplicationMallocFailedHook(void)
{
  printf("FATAL: FreeRTOS heap allocation failed!\r\n");
  Error_Handler();
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}
