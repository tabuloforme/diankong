#include "stm32f1xx_hal.h"

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

ADC_HandleTypeDef hadc1;

volatile uint32_t adc_value=0;
volatile uint32_t adc_mv=0;
volatile uint32_t ccr_now=1500;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_ADC1_Init(void);

int main(void){
  uint32_t i=0;
  uint32_t sum=0;
  uint32_t target=0;
  uint32_t last_ms=0;

  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_ADC1_Init();

  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, ccr_now);

  HAL_ADCEx_Calibration_Start(&hadc1);

  while (1){

    sum=0;
    for (i=0; i < 8U; i++){
      HAL_ADC_Start(&hadc1);
      HAL_ADC_PollForConversion(&hadc1, 5U);
      sum+=HAL_ADC_GetValue(&hadc1);
    }

    adc_value=sum / 8U;
    adc_mv=adc_value * 3300U / 4095U;

    target=500U + adc_value * 2000U / 4095U;

    if (HAL_GetTick() - last_ms>=20U){
      last_ms=HAL_GetTick();

      if (ccr_now + 20U < target){
        ccr_now+=20U;
      }
      else if (ccr_now > target + 20U){
        ccr_now-=20U;
      }
      else{
        ccr_now=target;
      }

      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, ccr_now);
    }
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
  oc.Pulse=3000;
  oc.OCPolarity=TIM_OCPOLARITY_HIGH;
  oc.OCFastMode=TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(&htim2, &oc, TIM_CHANNEL_2);
}

static void MX_ADC1_Init(void){
  ADC_ChannelConfTypeDef ch={0};

  __HAL_RCC_ADC1_CLK_ENABLE();

  hadc1.Instance=ADC1;
  hadc1.Init.ScanConvMode=ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode=DISABLE;
  hadc1.Init.DiscontinuousConvMode=DISABLE;
  hadc1.Init.ExternalTrigConv=ADC_SOFTWARE_START;
  hadc1.Init.DataAlign=ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion=1;
  HAL_ADC_Init(&hadc1);

  ch.Channel=ADC_CHANNEL_0;
  ch.Rank=ADC_REGULAR_RANK_1;
  ch.SamplingTime=ADC_SAMPLETIME_239CYCLES_5;
  HAL_ADC_ConfigChannel(&hadc1, &ch);
}