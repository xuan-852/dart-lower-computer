#pragma once
#include "stm32f1xx_hal.h"
#define LED1_GPIO_Port 0
#define LED1_Pin 1
#define GPIO_PIN_SET 1
#define GPIO_PIN_RESET 0
void HAL_GPIO_WritePin(int port, int pin, int state);
uint32_t HAL_RCC_GetHCLKFreq(void);
