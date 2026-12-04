#include "sr04.h"
#include "pid.h"

extern TIM_HandleTypeDef htim3;

uint16_t count;
float distance;

void RCCdelay_us(uint32_t udelay)
{
  __IO uint32_t Delay = udelay * 72 / 8;//(SystemCoreClock / 8U / 1000000U)
    //见stm32f1xx_hal_rcc.c -- static void RCC_Delay(uint32_t mdelay)
  do
  {
    __NOP();
  }
  while (Delay --);
}

void GET_Distance(void)
{
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);
	RCCdelay_us(12);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);
}

// 所有外部中断调用
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if(GPIO_Pin == GPIO_PIN_2)  // 如果是GPIO2产生中断，执行超声波测距
	{
		if(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_SET)
		{
			__HAL_TIM_SetCounter(&htim3, 0);
			HAL_TIM_Base_Start(&htim3);
		}
		else
		{
			HAL_TIM_Base_Stop(&htim3);
			count = __HAL_TIM_GetCounter(&htim3);
			distance = count / 1000000 * 340 * 100 / 2;
		}
	}
	if(GPIO_Pin == GPIO_PIN_5)  // 如果是GPIO5产生的中断，执行电机控制
		Control();								// 电机控制函数来源于"pid.c"
}
