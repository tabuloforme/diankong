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
#include "CRCs.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PD */
#define BUF_SIZE    128
#define CHECK_EN      1
#define DEBUG_ON        1
/* USER CODE END PD */

/* USER CODE BEGIN PV */
static uint8_t  rxbuf[BUF_SIZE];
static uint16_t readpos;

static uint8_t  cmdbuf[3];
static uint8_t  cmdlen;

static uint8_t  sendbuf[64];
static uint8_t  usbbuf[64];
/* USER CODE END PV */

void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static uint8_t get_crc8(const uint8_t *d, uint8_t len);
static void    set_angle(uint8_t deg);
static void    deal_cmd(uint8_t *f);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

static uint8_t get_crc8(const uint8_t *d, uint8_t len)
{
  return CRC08_Calculate((uint8_t *)d, (uint32_t)len);
}

static void set_angle(uint8_t deg)
{
  if (deg > 180) deg = 180;
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (uint32_t)(500 + (uint16_t)deg * 2000 / 180));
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

  set_angle(deg);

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
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  set_angle(90);
  HAL_UART_Receive_DMA(&huart1, rxbuf, BUF_SIZE);

  HAL_Delay(200);
  printf("\r\n=== hw3-1 串口控舵机 ===\r\n");
  printf("UART1 115200 8N1 | USB CDC\r\n");
  printf("cmd: A5 <deg> <get_crc8>  (HEX)\r\n");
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
