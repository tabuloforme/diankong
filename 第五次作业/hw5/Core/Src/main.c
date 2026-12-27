/*
 * ============================================================================
 *  电控组第五次培训作业（FreeRTOS）—— main.c
 * ============================================================================
 * 这个文件是 CubeMX 自动生成的，只做三件事：
 *   1. 把芯片时钟、各个外设初始化好（GPIO / ADC / TIM2 / USART1 ...）
 *   2. 调用 MX_FREERTOS_Init()，让 freertos.c 去创建任务、队列、互斥锁
 *   3. 调用 osKernelStart() 启动调度器
 *
 * ★ 真正的业务代码（5 个任务函数、串口解析、斜坡限速…）都在
 *   Core/Src/freertos.c 里，不在这个文件里！
 *   main.c 里看到 osKernelStart() 之后，CPU 就交给 FreeRTOS 调度了，
 *   后面的 while(1) 永远不会执行（所以这里是空的）。
 * ============================================================================
 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"     /* CMSIS-RTOS2 的接口：osThreadNew / osMessageQueueGet 等都在这里声明 */
#include "adc.h"          /* ADC1：PA0 读电位器（hadc1 在 adc.c 里定义） */
#include "can.h"          /* CAN：第四次作业留下的配置，这次没用到（不影响） */
#include "dma.h"          /* DMA：第四次作业留下的配置，这次用的是串口中断，没用到 DMA */
#include "spi.h"          /* SPI1：第四次作业留下的配置，这次没用到 */
#include "tim.h"          /* TIM2：CH2(PA1) 输出 50Hz PWM 给舵机（htim2 在 tim.c 里定义） */
#include "usart.h"        /* USART1：PA9/PA10，115200，跟电脑通信（huart1 在 usart.c 里定义） */
#include "gpio.h"         /* GPIO：PA0/PA1/PB0/PC13 等引脚初始化 */

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
/* 这个文件里没有任何自定义变量；共享变量 g_ctrl 等等都在 freertos.c 里 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);   /* 下面定义的时钟配置函数 */
void MX_FREERTOS_Init(void);     /* 这个函数在 freertos.c 里（创建任务/队列/互斥锁） */
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/*
 * 这里一般放“用户自己的函数”。
 * 本工程的自定义函数（任务、串口解析等）没有放在 main.c，而是都放在 freertos.c 里，
 * 这样 CubeMX 重新生成代码的时候不会把它们覆盖掉。
 */
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  /* —— 1. 开机之后最先跑到这里（main 函数入口） —— */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();
  /*
   * HAL_Init()：复位所有外设，初始化 Flash 接口；
   * 并调用 HAL_InitTick() 设置 HAL 的 1ms 时基。
   * 注意：因为启用了 FreeRTOS，CubeMX 把 HAL 的时基配成了 TIM4
   * （见下面的 HAL_TIM_PeriodElapsedCallback 和 stm32f1xx_hal_timebase_tim.c），
   * SysTick 留给 FreeRTOS 当 1ms 的系统节拍。
   */

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();
  /* 把主时钟配成 72MHz（HSE 8MHz × PLL 9倍），详见下面 SystemClock_Config 的注释 */

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();          /* 引脚：PC13 输出（LED）、PB0 上拉输入（按键）等，具体在 gpio.c */
  MX_DMA_Init();           /* DMA 初始化（第四次作业留下来，本次没用） */
  MX_CAN_Init();           /* CAN 初始化（第四次作业留下来，本次没用） */
  MX_SPI1_Init();          /* SPI1 初始化（第四次作业留下来，本次没用） */
  MX_USART1_UART_Init();   /* 串口1：PA9=TX / PA10=RX，115200 8N1，具体在 usart.c */
  MX_ADC1_Init();          /* ADC1：PA0=IN0，单次转换，采样时间55.5周期，具体在 adc.c */
  MX_TIM2_Init();          /* TIM2：PSC=71、ARR=19999 → 50Hz，CH2 是 PWM 输出(PA1)，详见 tim.c */
  /* USER CODE BEGIN 2 */
  /*
   * 外设都初始化好了。
   * 上电先做一次 ADC 自校准（F1 的 ADC 每次上电最好校准一下，之后读出来才准）。
   * 这一步是在“调度器启动之前”，HAL 的函数可以放心调。
   */
  HAL_ADCEx_Calibration_Start(&hadc1);   /* 上电先校准 ADC1 */
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in cmsis_os2.c) */
  /*
   * osKernelInitialize()：初始化 FreeRTOS 内核（调度器还没开始跑）。
   */

  MX_FREERTOS_Init();
  /*
   * ★ 这个函数在 freertos.c 里！
   *   它会：
   *     - g_ctrl_mutex = osMutexNew(NULL);            创建互斥锁
   *     - g_rx_queue   = osMessageQueueNew(32,1,NULL); 创建串口队列
   *     - osThreadNew(...) ×5 创建 5 个任务：
   *         InputTask / ServoTask / LedTask / UartTask / MonitorTask
   *   任务只是被创建出来（处于就绪态），还没有开始执行。
   */

  /* Start scheduler */
  osKernelStart();
  /*
   * ★ 启动调度器。从这里开始 CPU 就交给 FreeRTOS 管理：
   *   按照任务优先级，先运行最高优先级的 ServoTask，
   *   然后 InputTask、UartTask、LedTask、MonitorTask 轮着跑；
   *   任何任务调用 vTaskDelay/osDelay、或者阻塞在队列/互斥锁上时，
   *   会自动把 CPU 让给别的任务。
   *   —— 所以这之后的代码不会被执行，真正的工作都在 freertos.c 的 5 个任务函数里。
   */

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  /*
   * 时钟树：8MHz 外部晶振(HSE) → PLL 9 倍 → 72MHz 系统时钟
   *   HCLK  = 72MHz   （CPU 主频）
   *   APB1  = 36MHz   （TIM2 挂在 APB1，定时器时钟是 72MHz）
   *   APB2  = 72MHz
   *   ADC   = APB2/6 = 12MHz（ADC 最高只能 14MHz，所以要 /6）
   * TIM2 的 50Hz：72MHz / (PSC+1=72) / (ARR+1=20000) = 50Hz
   */
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;  /* 用外部高速晶振 HSE */
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;                    /* 打开 HSE */
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;     /* HSE 不分频：8MHz */
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;                    /* 内部 RC 也留着 */
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;                /* 打开 PLL 倍频 */
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;        /* PLL 的输入来自 HSE */
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;                /* 8MHz × 9 = 72MHz */
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;   /* 系统时钟 = PLL 输出 72MHz */
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;          /* AHB = 72MHz */
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;           /* APB1 = 36MHz（TIM2 的时钟仍 72MHz） */
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;           /* APB2 = 72MHz */

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* ADC 时钟：APB2 72MHz / 6 = 12MHz（ADC 最大 14MHz） */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/*
 * USER CODE 4 是 CubeMX 留给我们放“自己函数”的地方（在 main 之后）。
 * 本工程的函数都放在 freertos.c，这里空着。
 */
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM4 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */
  /*
   * TIM4 每 1ms 进一次中断，这里调用 HAL_IncTick() 让 HAL_GetTick() 的计数 +1。
   * 为什么要用 TIM4？因为 SysTick 被 FreeRTOS 拿去当 1ms 的系统节拍了，
   * HAL 的时基就用另一个定时器 TIM4（CubeMX 里 SYS→Timebase Source=TIM4）。
   * 这样串口 HAL_UART_Transmit 的超时、key_event() 里的 HAL_GetTick() 才能正常工作。
   */
  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM4)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /*
   * 哪个初始化/操作失败了（HAL 返回 != HAL_OK）就会进到这里：
   * 关中断后死循环，方便调试时发现是哪里配置错了。
   */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
