#include "stm32f1xx_hal.h"

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);

int main(void){
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_TIM3_Init();
  MX_TIM2_Init();

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_Base_Start_IT(&htim3);

  while (1){
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
  static uint16_t ccr=0;
  static uint8_t  dir=1;
  static uint16_t tick20=0;
  static uint16_t servo=1000;
  static uint8_t  sdir=1;

  if (htim->Instance!=TIM3){
    return;
  }

  if (dir==1U){
    if (ccr < 999U) { ccr++; }
    else            { dir=0; }
  }
  else{
    if (ccr > 0U) { ccr--; }
    else          { dir=1; }
  }
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, ccr);

  tick20++;
  if (tick20>=20U){
    tick20=0;

    if (sdir==1U){
      if (servo < 5000U) { servo+=20; }
      else               { sdir=0; }
    }
    else{
      if (servo > 1000U) { servo-=20; }
      else               { sdir=1; }
    }
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, servo);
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
  TIM_OC_InitTypeDef oc={0};

  __HAL_RCC_TIM3_CLK_ENABLE();

  htim3.Instance=TIM3;
  htim3.Init.Prescaler=72 - 1;
  htim3.Init.CounterMode=TIM_COUNTERMODE_UP;
  htim3.Init.Period=1000 - 1;
  htim3.Init.AutoReloadPreload=TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_PWM_Init(&htim3);

  oc.OCMode=TIM_OCMODE_PWM1;
  oc.Pulse=0;
  oc.OCPolarity=TIM_OCPOLARITY_HIGH;
  oc.OCFastMode=TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_1);

  HAL_NVIC_SetPriority(TIM3_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(TIM3_IRQn);
}

static void MX_TIM2_Init(void){
  TIM_OC_InitTypeDef oc={0};

  __HAL_RCC_TIM2_CLK_ENABLE();

  htim2.Instance=TIM2;
  htim2.Init.Prescaler=72 - 1;
  htim2.Init.CounterMode=TIM_COUNTERMODE_UP;
  htim2.Init.Period=20000 - 1;
  htim2.Init.AutoReloadPreload=TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_PWM_Init(&htim2);

  oc.OCMode=TIM_OCMODE_PWM1;
  oc.Pulse=1000;
  oc.OCPolarity=TIM_OCPOLARITY_HIGH;
  oc.OCFastMode=TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(&htim2, &oc, TIM_CHANNEL_2);
}

