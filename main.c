#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

ADC_HandleTypeDef hatc1;
UART_HandleTypeDef huart2;

QueueHandle_t xTempQueue = NULL;
TaskHandle_t xSensorTaskHandle = NULL;
TaskHandle_t xControllerTaskHandle = NULL;

#define TARGET_TEMP 22.0f
#define HYSTERESIS  0.5f

void vSensorMonitorTask(void *pvParameters);
void vActuatorControllerTask(void *pvParameters);

int main(void)
{
  HAL_Init();
  
  SystemClock_Config();
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_USART2_UART_Init();

  xTempQueue = xQueueCreate(5, sizeof(float));

  if (xTempQueue != NULL) 
  {
    xTaskCreate(vSensorMonitorTask, "SensorTask", 128, NULL, 3, &xSensorTaskHandle);
    xTaskCreate(vActuatorControllerTask, "CtrlTask", 128, NULL, 2, &xControllerTaskHandle);
    vTaskStartScheduler();
  }

  while (1);
}

void vSensorMonitorTask(void *pvParameters)
{
  uint32_t raw_adc_val = 0;
  float calculated_temp = 0.0f;
  TickType_t xLastWakeTime;
  const TickType_t xFrequency = pdMS_TO_TICKS(500); // Sample every 500ms

  xLastWakeTime = xTaskGetTickCount();

  for(;;)
  {
    HAL_ADC_Start(&hatc1);
    if (HAL_ADC_PollForConversion(&hatc1, 10) == HAL_OK)
    {
      raw_adc_val = HAL_ADC_GetValue(&hatc1);
      calculated_temp = ((float)raw_adc_val / 4095.0f) * 50.0f;
      xQueueSend(xTempQueue, &calculated_temp, 0);
    }
    HAL_ADC_Stop(&hatc1);

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void vActuatorControllerTask(void *pvParameters)
{
  float received_temp = 0.0f;

  for(;;)
  {
    if (xQueueReceive(xTempQueue, &received_temp, portMAX_DELAY) == pdTRUE)
    {
      if (received_temp < (TARGET_TEMP - HYSTERESIS))
      {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET); // LED or Relay Pin
      }
      else if (received_temp > (TARGET_TEMP + HYSTERESIS))
      {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
      }
    }
  }
}