/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : 电控组第五次培训作业 —— FreeRTOS 多任务控制系统
  *
  *   代码来源（复用之前上传 GitHub 的作业，不重写）：
  *     · 第三次作业/1：get_crc8 / set_angle / comm_send / deal_cmd / comm_feed
  *     · 第四次作业  ：key_event（按键消抖）、led_on
  *     · 第二次作业/5：ADC 8 次平均采样、CCR 限速（500 + ADC*2000/4095）
  *   新增部分：FreeRTOS 的任务函数外壳、队列/互斥锁、心跳监控、STEP 调参
  *
  *   任务： InputTask   电位器 ADC + 按键（消抖、模式切换）
  *          ServoTask   20ms 周期，舵机 PWM + 斜坡限速
  *          LedTask     按模式指示 LED（1Hz / 常亮 / 5Hz / 离线 10Hz 报警）
  *          UartTask    串口 3 字节帧解析（A5 角度 CRC8）+ STEP 调参
  *          MonitorTask 上位机心跳监控（1s 无有效帧 → 回中 + 报警）
  *
  *   引脚： PA0 = ADC1_IN0 电位器
  *          PA1 = TIM2_CH2 舵机 PWM（PSC=71, ARR=19999 → 50Hz）
  *          PA9/PA10 = USART1 115200 8N1
  *          PB0 = 按键（上拉，按下为低）
  *          PC13 = LED（低电平点亮）
  ******************************************************************************
  */
/* USER CODE END Header */

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "CRCs.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PTD */
typedef struct
{
  uint8_t  mode;             /* 0=无力归中  1=手控  2=上位机 */
  uint8_t  pot_angle;        /* 手控：电位器换算出的角度 0~180 */
  uint8_t  pc_angle;         /* 上位机发来的目标角度 0~180 */
  uint8_t  pc_online;        /* 1=上位机心跳正常，0=离线 */
  uint16_t ramp_step;        /* 斜坡限速步长：每 20ms 最多变化多少度 */
  uint32_t last_frame_tick;  /* 最近一次收到有效帧的时刻 */
} control_t;
/* USER CODE END PTD */

/* USER CODE BEGIN PD */
#define MODE_CENTER   0U
#define MODE_MANUAL   1U
#define MODE_PC       2U

#define RX_QUEUE_LEN  32U      /* 串口接收队列：32 个字节 */
#define DEFAULT_STEP  2U       /* 默认 2°/20ms = 100°/s */
#define LINK_TIMEOUT  1000U    /* 上位机心跳超时 1s */
#define POT_ADC_FULL  1365U    /* 电位器实测满量程：转到底只到约 1/3（1365），否则用 4095 */

/* 第三次作业 main.c 里原有的调试开关和命令缓冲 */
#define CHECK_EN      1
#define DEBUG_ON      1
/* USER CODE END PD */

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* USER CODE BEGIN Variables */
static control_t g_ctrl;              /* 多任务共享的控制数据，用 g_ctrl_mutex 保护 */
static osMutexId_t g_ctrl_mutex = NULL;

static osMessageQueueId_t g_rx_queue = NULL;  /* 串口中断 → UartTask 的消息队列 */
static uint8_t g_rx_byte = 0;                 /* HAL_UART_Receive_IT 的单字节缓冲 */

static osThreadId_t g_input_task = NULL;
static osThreadId_t g_servo_task = NULL;
static osThreadId_t g_led_task = NULL;
static osThreadId_t g_uart_task = NULL;
static osThreadId_t g_monitor_task = NULL;

/* ↓↓↓ 以下变量照搬第三次作业 1/Core/Src/main.c 的串口解析代码 ↓↓↓ */
static uint8_t  cmdbuf[3];
static uint8_t  cmdlen;
static uint8_t  sendbuf[64];

/* ↓↓↓ 第二次作业 3/5 的 ADC 变量 ↓↓↓ */
volatile uint32_t adc_value = 0;
volatile uint32_t adc_mv = 0;
/* USER CODE END Variables */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void StartInputTask(void *argument);
static void StartServoTask(void *argument);
static void StartLedTask(void *argument);
static void StartUartTask(void *argument);
static void StartMonitorTask(void *argument);

static void ctrl_lock(void);
static void ctrl_unlock(void);
static void led_on(void);
static void handle_text_cmd(char *line);

/* 第三次作业原有函数 */
static uint8_t get_crc8(const uint8_t *d, uint8_t len);
static void    set_angle(uint8_t deg);
static void    deal_cmd(uint8_t *f);
void           comm_send(const uint8_t *data, uint16_t len);
void           comm_feed(uint8_t *d, uint32_t n);

/* 第四次作业原有函数 */
static uint8_t key_event(void);
/* USER CODE END FunctionPrototypes */

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

static const osThreadAttr_t g_input_attr = {
  .name = "InputTask", .stack_size = 256 * 4, .priority = (osPriority_t)osPriorityAboveNormal,
};
static const osThreadAttr_t g_servo_attr = {
  .name = "ServoTask", .stack_size = 256 * 4, .priority = (osPriority_t)osPriorityHigh,
};
static const osThreadAttr_t g_led_attr = {
  .name = "LedTask",   .stack_size = 128 * 4, .priority = (osPriority_t)osPriorityLow,
};
static const osThreadAttr_t g_uart_attr = {
  .name = "UartTask",  .stack_size = 256 * 4, .priority = (osPriority_t)osPriorityNormal,
};
static const osThreadAttr_t g_monitor_attr = {
  .name = "MonitorTask", .stack_size = 128 * 4, .priority = (osPriority_t)osPriorityLow,
};

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  /* 上电默认：无力/归中模式，舵机目标 90°，等待第一次按键或有效帧 */
  g_ctrl.mode            = MODE_CENTER;
  g_ctrl.pot_angle       = 90;
  g_ctrl.pc_angle        = 90;
  g_ctrl.pc_online       = 0;
  g_ctrl.ramp_step       = DEFAULT_STEP;
  g_ctrl.last_frame_tick = 0;
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* 共享控制数据的互斥锁（带优先级继承，防止优先级反转） */
  g_ctrl_mutex = osMutexNew(NULL);
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* add timers, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* 串口中断往这个队列里放字节，UartTask 从这里面阻塞取字节 */
  g_rx_queue = osMessageQueueNew(RX_QUEUE_LEN, sizeof(uint8_t), NULL);
  /* USER CODE END RTOS_QUEUES */

  /* USER CODE BEGIN RTOS_THREADS */
  /* 创建 4 个业务任务 + 1 个心跳监控任务 */
  g_input_task   = osThreadNew(StartInputTask,   NULL, &g_input_attr);
  g_servo_task   = osThreadNew(StartServoTask,   NULL, &g_servo_attr);
  g_led_task     = osThreadNew(StartLedTask,     NULL, &g_led_attr);
  g_uart_task    = osThreadNew(StartUartTask,    NULL, &g_uart_attr);
  g_monitor_task = osThreadNew(StartMonitorTask, NULL, &g_monitor_attr);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */
}

/* USER CODE BEGIN Application */

/* 加锁 / 解锁：共享控制结构体只在持有互斥锁时读写 */
static void ctrl_lock(void)
{
  osMutexAcquire(g_ctrl_mutex, osWaitForever);
}

static void ctrl_unlock(void)
{
  osMutexRelease(g_ctrl_mutex);
}

static void led_on(void) { HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET); }

/* ========================================================================= */
/* 以下函数来自第三次作业 1/Core/Src/main.c（原样搬过来，只做注释标明的必要改动） */
/* ========================================================================= */

static uint8_t get_crc8(const uint8_t *d, uint8_t len)
{
  return CRC08_Calculate((uint8_t *)d, (uint32_t)len);
}

/* 原代码是 TIM_CHANNEL_1（PA0）；本次 PA0 给 ADC 用，舵机接 PA1，
   所以这里只把通道改成 TIM_CHANNEL_2 —— 换算公式没有动 */
static void set_angle(uint8_t deg)
{
  if (deg > 180) deg = 180;
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, (uint32_t)(500 + (uint16_t)deg * 2000 / 180));
}

void comm_send(const uint8_t *data, uint16_t len)
{
  if (len > sizeof(sendbuf)) len = sizeof(sendbuf);
  memcpy(sendbuf, data, len);
  HAL_UART_Transmit(&huart1, sendbuf, len, 100);
}

static void deal_cmd(uint8_t *f)
{
  if (f[0] != 0xA5) return;

  uint8_t deg = f[1];
  uint8_t crc = get_crc8(f, 2);

#if CHECK_EN
  if (crc != f[2])
  {
#if DEBUG_ON

    printf("CRC ERR: got %02X, expect %02X\r\n", f[2], crc);
#endif
    return;
  }
#endif

  if (deg > 180) deg = 180;

  /* 原代码这里是 set_angle(deg);（直接改 PWM）。
     现在舵机由 ServoTask 每 20ms 做斜坡输出，所以这里只把目标角写进
     互斥锁保护的控制结构体，由 ServoTask 平滑地走过去。 */
  ctrl_lock();
  g_ctrl.pc_angle        = deg;
  g_ctrl.last_frame_tick = HAL_GetTick();
  g_ctrl.pc_online       = 1U;
  ctrl_unlock();

  uint8_t tx[3] = { 0xA5, deg, crc };
  comm_send(tx, 3);

#if DEBUG_ON
  printf("ANGLE %d -> CCR %d\r\n", deg, (int)(500 + (uint16_t)deg * 2000 / 180));
#endif
}

void comm_feed(uint8_t *d, uint32_t n)
{
  for (uint32_t i = 0; i < n; i++)
  {
    uint8_t b = d[i];

    if (cmdlen == 0)
    {
      if (b == 0xA5) cmdbuf[cmdlen++] = b;
      continue;
    }

    cmdbuf[cmdlen++] = b;
    if (cmdlen >= 3)
    {
      cmdlen = 0;
      deal_cmd(cmdbuf);
    }
  }
}

/* ========================================================================= */
/* 以下来自第四次作业 main.c 的按键消抖函数（原样，变量名还是拼音） */
/* ========================================================================= */
static uint8_t key_event(void)
{
  static uint8_t wen_ding_zhuang_tai = 1, shang_ci_cai_yang = 1;
  static uint32_t bian_hua_shi_ke = 0;
  uint8_t dang_qian_cai_yang = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) ? 1 : 0;

  if (dang_qian_cai_yang != wen_ding_zhuang_tai)
  {
    if (dang_qian_cai_yang != shang_ci_cai_yang) { shang_ci_cai_yang = dang_qian_cai_yang; bian_hua_shi_ke = HAL_GetTick(); }
    else if ((HAL_GetTick() - bian_hua_shi_ke) > 20)
    {
      wen_ding_zhuang_tai = dang_qian_cai_yang;
      if (wen_ding_zhuang_tai == 0) return 1;
    }
  }
  else
  {
    shang_ci_cai_yang = wen_ding_zhuang_tai;
  }
  return 0;
}

/* ------------------------------------------------------------------------- */
/* 输入采集任务：20ms 周期读电位器 ADC，并扫描按键（消抖后循环切换模式） */
/*   ADC 采样代码照搬第二次作业 5/main.c 的“旋钮控舵机” */
/* ------------------------------------------------------------------------- */
static void StartInputTask(void *argument)
{
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();
  uint32_t i = 0;
  uint32_t sum = 0;
  uint32_t target = 0;

  for (;;)
  {
    /* ↓↓↓ 第二次作业 5/main.c 的 ADC 采样段 ↓↓↓ */
    sum = 0;
    for (i = 0; i < 8U; i++)
    {
      HAL_ADC_Start(&hadc1);
      HAL_ADC_PollForConversion(&hadc1, 5U);
      sum += HAL_ADC_GetValue(&hadc1);
    }

    adc_value = sum / 8U;
    adc_mv = adc_value * 3300U / 4095U;

    target = adc_value * 180U / POT_ADC_FULL; /* 0~满量程 → 0~180 度（按实测的电位器满量程换算） */
    if (target > 180U) target = 180U;

    /* 电位器是模拟量：不用按键的“消抖”，要防的是 ADC 噪声。
       8 次平均之后再做一个一阶低通（α=1/4）+ 1° 死区，
       避免舵机跟着一两度的毛刺原地抖。 */
    static uint32_t pot_f10 = 900U;   /* 滤波后的角度 × 10，初值 90.0° */
    static uint32_t pot_out = 90U;    /* 实际给舵机的目标角度 */
    pot_f10 = (pot_f10 * 3U + target * 10U + 2U) / 4U;
    uint32_t new_angle = (pot_f10 + 5U) / 10U;
    if (new_angle > pot_out + 1U) pot_out = new_angle;
    else if (new_angle + 1U < pot_out) pot_out = new_angle;

    ctrl_lock();
    g_ctrl.pot_angle = (uint8_t)pot_out;
    ctrl_unlock();

    /* 按键：用第四次作业的 key_event() 判断一次短按 */
    if (key_event())
    {
      ctrl_lock();
      uint8_t m = (uint8_t)((g_ctrl.mode + 1U) % 3U);   /* 归中 → 手控 → 上位机 → 归中 */
      g_ctrl.mode = m;
      if (m == MODE_PC)
      {
        /* 进入上位机模式：先给 1s 宽限，不发帧超时才报警 */
        g_ctrl.pc_online = 1U;
        g_ctrl.last_frame_tick = HAL_GetTick();
      }
      ctrl_unlock();
    }

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20));
  }
}

/* ------------------------------------------------------------------------- */
/* 舵机控制任务：严格 20ms（50Hz）周期，带斜坡限速（复用 set_angle 输出） */
/* ------------------------------------------------------------------------- */
static void StartServoTask(void *argument)
{
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();
  uint8_t cur_angle = 90;      /* 当前输出角度，上电 90° */

  /* 50Hz PWM：CCR 500~2500 对应 0.5~2.5ms（0°~180°） */
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 1500);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

  for (;;)
  {
    uint8_t mode, pot, pc, online;
    uint16_t step;

    ctrl_lock();
    mode   = g_ctrl.mode;
    pot    = g_ctrl.pot_angle;
    pc     = g_ctrl.pc_angle;
    online = g_ctrl.pc_online;
    step   = g_ctrl.ramp_step;
    ctrl_unlock();

    /* 根据当前模式决定目标角度；离线时回到 90° 安全中位 */
    uint8_t target = 90U;
    if (mode == MODE_MANUAL)
    {
      target = pot;
    }
    else if (mode == MODE_PC && online)
    {
      target = pc;
    }

    /* 斜坡限速：每个 20ms 周期最多变化 step 度（和第二次作业 CCR 限速思路一样） */
    int new_angle = (int)cur_angle;
    if (new_angle < (int)target)
    {
      new_angle += (int)step;
      if (new_angle > (int)target) new_angle = (int)target;
    }
    else if (new_angle > (int)target)
    {
      new_angle -= (int)step;
      if (new_angle < (int)target) new_angle = (int)target;
    }
    cur_angle = (uint8_t)new_angle;

    set_angle(cur_angle);   /* 第三次作业的 set_angle(deg) 直接输出 CCR */

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20));
  }
}

/* ------------------------------------------------------------------------- */
/* LED 状态指示任务 */
/*   mode0 归中：1Hz 慢闪（toggle 500ms） */
/*   mode1 手控：常亮 */
/*   mode2 上位机在线：5Hz 快闪（toggle 100ms） */
/*   mode2 离线报警：10Hz 高频闪（toggle 50ms） */
/* ------------------------------------------------------------------------- */
static void StartLedTask(void *argument)
{
  (void)argument;
  TickType_t last_toggle = xTaskGetTickCount();
  uint8_t prev_mode = 0xFF, prev_online = 0xFF;

  for (;;)
  {
    uint8_t mode, online;
    ctrl_lock();
    mode   = g_ctrl.mode;
    online = g_ctrl.pc_online;
    ctrl_unlock();

    if (mode != prev_mode || online != prev_online)
    {
      prev_mode = mode;
      prev_online = online;
      last_toggle = xTaskGetTickCount();
    }

    if (mode == MODE_MANUAL)
    {
      led_on();                                   /* 常亮 */
    }
    else
    {
      uint32_t interval_ms;
      if (mode == MODE_CENTER)      interval_ms = 500U;   /* 1Hz */
      else if (online)              interval_ms = 100U;   /* 5Hz */
      else                          interval_ms = 50U;    /* 10Hz 报警 */

      if ((xTaskGetTickCount() - last_toggle) >= pdMS_TO_TICKS(interval_ms))
      {
        last_toggle = xTaskGetTickCount();
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

/* ------------------------------------------------------------------------- */
/* 串口解析任务：阻塞等待字节队列 → 复用第三次作业的 comm_feed 解析 3 字节帧 */
/*              另加 ASCII 文本指令 STEP=n / STEP? （进阶4 新增） */
/* ------------------------------------------------------------------------- */
static void StartUartTask(void *argument)
{
  (void)argument;

  char line[32];
  uint8_t line_len = 0;
  uint8_t b;

  printf("\r\n=== hw5 FreeRTOS 多任务控制 ===\r\n");
  printf("串口帧: A5 <角度0-180> <CRC8> (HEX)\r\n");
  printf("调参: STEP=5 回车 -> 每个20ms最多变化5度\r\n");
  printf("按键: 归中 -> 手控 -> 上位机 -> 归中\r\n");

  /* 启动接收中断：每收到 1 字节 → 回调里放进队列 */
  HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1);

  for (;;)
  {
    if (osMessageQueueGet(g_rx_queue, &b, NULL, osWaitForever) != osOK)
      continue;

    if (cmdlen > 0 || b == 0xA5U)
    {
      /* 二进制帧：交给第三次作业的 comm_feed()，收满 3 字节会调 deal_cmd() */
      comm_feed(&b, 1);
    }
    else
    {
      /* ASCII 文本命令：按行（\r 或 \n 结束） */
      if (b == '\r' || b == '\n')
      {
        if (line_len > 0U)
        {
          line[line_len] = '\0';
          line_len = 0;
          handle_text_cmd(line);
        }
      }
      else if (line_len < (uint8_t)(sizeof(line) - 1U))
      {
        line[line_len++] = (char)b;
      }
    }
  }
}

/* ASCII 调参命令：STEP=n 设置斜坡步长；STEP? 查询；回显当前值 */
static void handle_text_cmd(char *line)
{
  if (strncmp(line, "STEP=", 5) == 0)
  {
    int v = atoi(line + 5);
    if (v < 1)   v = 1;
    if (v > 180) v = 180;

    ctrl_lock();
    g_ctrl.ramp_step = (uint16_t)v;
    ctrl_unlock();

    printf("STEP=%d\r\n", v);
  }
  else if (strncmp(line, "STEP?", 5) == 0)
  {
    uint16_t v;
    ctrl_lock();
    v = g_ctrl.ramp_step;
    ctrl_unlock();
    printf("STEP=%d\r\n", (int)v);
  }
  else if (strncmp(line, "ADC?", 4) == 0)
  {
    uint8_t p;
    ctrl_lock();
    p = g_ctrl.pot_angle;
    ctrl_unlock();
    printf("ADC=%u POT=%u\r\n", (unsigned)adc_value, (unsigned)p);
  }
}

/* ------------------------------------------------------------------------- */
/* 心跳监控任务：每 50ms 检查一次，上位机模式 1s 无有效帧 → 离线（舵机回中 + 报警） */
/* ------------------------------------------------------------------------- */
static void StartMonitorTask(void *argument)
{
  (void)argument;

  for (;;)
  {
    osDelay(pdMS_TO_TICKS(50));

    ctrl_lock();
    if (g_ctrl.mode == MODE_PC && g_ctrl.pc_online)
    {
      if ((HAL_GetTick() - g_ctrl.last_frame_tick) > LINK_TIMEOUT)
      {
        g_ctrl.pc_online = 0;      /* 离线：舵机任务回 90°，LED 任务转 10Hz 报警 */
      }
    }
    ctrl_unlock();
  }
}

/* ------------------------------------------------------------------------- */
/* 串口接收完成回调（中断上下文，快进快出） */
/*   不在中断里解析帧：只是把收到的字节放进队列，再重新开接收 */
/* ------------------------------------------------------------------------- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    osMessageQueuePut(g_rx_queue, &g_rx_byte, 0U, 0U);   /* ISR 中 timeout 必须为 0 */
    HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1);
  }
}

/* MicroLIB 的 printf 重定向到串口 1（只在 UartTask 里用 printf，没有并发冲突） */
int fputc(int ch, FILE *f)
{
  (void)f;
  uint8_t c = (uint8_t)ch;
  HAL_UART_Transmit(&huart1, &c, 1, 100);
  return ch;
}

/* USER CODE END Application */
