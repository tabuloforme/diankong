#include "stm32f1xx_hal.h"

TIM_HandleTypeDef htim3;

volatile uint8_t  key_state=0;
volatile uint8_t  key_event=0;
volatile uint32_t press_ms=0;
volatile uint32_t release_ms=0;
volatile uint32_t now_ms=0;
volatile uint8_t  fast=0;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);

int main(void){
  uint32_t dur=0;

  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_TIM3_Init();
  HAL_TIM_Base_Start_IT(&htim3);

  while (1){
    if (key_event==2){
      key_event=0;
      dur=release_ms - press_ms;

      if (dur>=1000U){
        if (fast==0){
          fast=1;
        }
        else{
          fast=0;
          HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
        }
      }
      else if (fast==0){
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
      }
    }
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
  static uint8_t  cnt=0;
  static uint32_t blink_cnt=0;
  uint8_t level;

  if (htim->Instance!=TIM3){
    return;
  }

  now_ms++;

  level=(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0)==GPIO_PIN_RESET) ? 1U : 0U;

  if (level!=key_state){
    cnt++;
    if (cnt>=20U){
      cnt=0;
      key_state=level;

      if (level==1U){
        press_ms=now_ms;
        key_event=1;
      }
      else{
        release_ms=now_ms;
        key_event=2;
      }
    }
  }
  else{
    cnt=0;
  }

  if (fast==1U){
    blink_cnt++;
    if (blink_cnt>=100U){
      blink_cnt=0;
      HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
    }
  }
  else{
    blink_cnt=0;
  }
}

void SystemClock_Config(void){
  RCC_OscInitTypeDef osc={0};
  RCC_ClkInitTypeDef clk={0};

  osc.OscillatorType=RCC_OSCILLATORTYPE_HSE;
  osc.HSEState=RCC_HSE_ON;
  osc.PLL.PLLState=RCC_PLL_ON;
  osc.PLL.PLLSource=RCC_PLLSOURCE_HSE;
  osc.PLL.PLLMUL=RCC_PLL_MUL9;
  HAL_RCC_OscConfig(&osc);

  clk.ClockType=RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider=RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider=RCC_HCLK_DIV2;
  clk.APB2CLKDivider=RCC_HCLK_DIV1;
  HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2);

  MODIFY_REG(RCC->CFGR, RCC_CFGR_ADCPRE, RCC_CFGR_ADCPRE_DIV6);
}

static void MX_GPIO_Init(void){
  GPIO_InitTypeDef gpio={0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_AFIO_CLK_ENABLE();

  gpio.Pin=GPIO_PIN_5;
  gpio.Mode=GPIO_MODE_OUTPUT_PP;
  gpio.Pull=GPIO_NOPULL;
  gpio.Speed=GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &gpio);

  gpio.Mode=GPIO_MODE_AF_PP;
  gpio.Speed=GPIO_SPEED_FREQ_HIGH;
  gpio.Pin=GPIO_PIN_6;
  HAL_GPIO_Init(GPIOA, &gpio);
  gpio.Pin=GPIO_PIN_1;
  HAL_GPIO_Init(GPIOA, &gpio);

  gpio.Pin=GPIO_PIN_0;
  gpio.Mode=GPIO_MODE_ANALOG;
  HAL_GPIO_Init(GPIOA, &gpio);

  gpio.Pin=GPIO_PIN_0;
  gpio.Mode=GPIO_MODE_INPUT;
  gpio.Pull=GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &gpio);
}

static void MX_TIM3_Init(void){
  __HAL_RCC_TIM3_CLK_ENABLE();

  htim3.Instance=TIM3;
  htim3.Init.Prescaler=72 - 1;
  htim3.Init.CounterMode=TIM_COUNTERMODE_UP;
  htim3.Init.Period=1000 - 1;
  HAL_TIM_Base_Init(&htim3);

  HAL_NVIC_SetPriority(TIM3_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(TIM3_IRQn);
}

