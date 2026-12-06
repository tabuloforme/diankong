/* USER CODE BEGIN Header */

/* USER CODE END Header */

#include "main.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include "usbd_cdc_if.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PD */
#define BUF_SIZE   128
#define STR_MAX        32

#define LED_PORT       GPIOC
#define LED_PIN        GPIO_PIN_13
#define KEY_PORT       GPIOB
#define KEY_PIN        GPIO_PIN_0
/* USER CODE END PD */

/* USER CODE BEGIN PV */
static uint8_t  rxbuf[BUF_SIZE];
static uint16_t readpos;
static char     strbuf[STR_MAX];
static uint8_t  slen;
static uint8_t  sendbuf[64];
static uint8_t  usbbuf[64];

typedef enum { ST_IDLE = 0, ST_WAIT, ST_LIT } state_t;
static state_t  state;
static uint32_t start_tick;
static uint32_t light_tick;
static uint32_t delay_ms;
static uint32_t rand_seed;
/* USER CODE END PV */

void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void led_ctrl(uint8_t on);
static void io_init(void);
static uint32_t my_rand(void);
static uint8_t key_scan(void);
static void deal_line(const char *s);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

static void led_ctrl(uint8_t on)
{
  HAL_GPIO_WritePin(LED_PORT, LED_PIN, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void io_init(void)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  g.Pin   = LED_PIN;
  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_PORT, &g);
  led_ctrl(0);

  g.Pin  = KEY_PIN;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(KEY_PORT, &g);
}

static uint32_t my_rand(void)
{
  rand_seed ^= rand_seed << 13;
  rand_seed ^= rand_seed >> 17;
  rand_seed ^= rand_seed << 5;
  return rand_seed;
}

static uint8_t key_scan(void)
{
  static uint8_t stable = 1, raw_last = 1;
  static uint32_t t_edge = 0;
  uint8_t raw = HAL_GPIO_ReadPin(KEY_PORT, KEY_PIN) ? 1 : 0;

  if (raw != stable)
  {
    if (raw != raw_last) { raw_last = raw; t_edge = HAL_GetTick(); }
    else if ((HAL_GetTick() - t_edge) > 20)
    {
      stable = raw;
      if (stable == 0) return 1;
    }
  }
  else
  {
    raw_last = stable;
  }
  return 0;
}

extern USBD_HandleTypeDef hUsbDeviceFS;
void comm_send(const uint8_t *data, uint16_t len)
{
  if (len > sizeof(sendbuf)) len = sizeof(sendbuf);
  memcpy(sendbuf, data, len);
  HAL_UART_Transmit(&huart1, sendbuf, len, 100);

  if (hUsbDeviceFS.pClassData != NULL)
  {
    memcpy(usbbuf, data, len);
    CDC_Transmit_FS(usbbuf, len);
  }
}

static void send_str(const char *s)
{
  comm_send((uint8_t *)s, (uint16_t)strlen(s));
}

static void deal_line(const char *s)
{
  if (strcmp(s, "START") == 0 || strcmp(s, "start") == 0)
  {

    rand_seed = HAL_GetTick() * 2654435761u + 12345u;
    if (rand_seed == 0) rand_seed = 0x12345678u;

    delay_ms = 1000u + (my_rand() % 2001u);
    start_tick = HAL_GetTick();
    state = ST_WAIT;
    led_ctrl(0);
    send_str("READY\r\n");
    return;
  }

  send_str("CMD?\r\n");
}

void comm_feed(uint8_t *d, uint32_t n)
{
  for (uint32_t i = 0; i < n; i++)
  {
    uint8_t b = d[i];
    if (b == '\n' || b == '\r')
    {
      if (slen > 0)
      {
        strbuf[slen] = 0;
        deal_line(strbuf);
        slen = 0;
      }
      continue;
    }
    if (slen < STR_MAX - 1) strbuf[slen++] = (char)b;
  }
}

/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_USB_DEVICE_Init();

  /* USER CODE BEGIN 2 */
  io_init();
  HAL_UART_Receive_DMA(&huart1, rxbuf, BUF_SIZE);
  HAL_Delay(200);
  printf("\r\n=== hw3-3 反应计时器 ===\r\n");
  printf("send: START\r\n");
  /* USER CODE END 2 */

  while (1)
  {
    /* USER CODE BEGIN 3 */

    uint16_t pos = (uint16_t)(BUF_SIZE - huart1.hdmarx->Instance->CNDTR);
    while (readpos != pos)
    {
      uint8_t b = rxbuf[readpos];
      readpos = (uint16_t)((readpos + 1) % BUF_SIZE);
      comm_feed(&b, 1);
    }

    uint32_t now = HAL_GetTick();

    if (state == ST_WAIT && (now - start_tick) >= delay_ms)
    {
      led_ctrl(1);
      light_tick = now;
      state = ST_LIT;
    }

    if (key_scan())
    {
      if (state == ST_WAIT)
      {

        led_ctrl(0);
        state = ST_IDLE;
        send_str("EARLY\r\n");
      }
      else if (state == ST_LIT)
      {

        led_ctrl(0);
        state = ST_IDLE;
        char buf[32];
        snprintf(buf, sizeof(buf), "TIME %lu ms\r\n", (unsigned long)(now - light_tick));
        send_str(buf);
      }

    }
    /* USER CODE END 3 */
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) Error_Handler();

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) Error_Handler();
}

/* USER CODE BEGIN 4 */

int fputc(int ch, FILE *f)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 20);
  return ch;
}
/* USER CODE END 4 */

void Error_Handler(void)
{
  __disable_irq();
  while (1) { }
}
