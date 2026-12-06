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
#define BUF_SIZE    128
#define STR_MAX         64
#define DEBUG_ON        1
/* USER CODE END PD */

/* USER CODE BEGIN PV */
static uint8_t  rxbuf[BUF_SIZE];
static uint16_t readpos;

static char     strbuf[STR_MAX];
static uint8_t  slen;

static char     str1[STR_MAX];
static char     str2[STR_MAX];
static uint8_t  linenum;

static uint8_t  sendbuf[80];
static uint8_t  usbbuf[80];
/* USER CODE END PV */

void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void handle_line(const char *s);
static void find_sub(const char *a, const char *b, char *out);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

static void find_sub(const char *a, const char *b, char *out)
{

  static uint16_t dp[STR_MAX][STR_MAX];
  int la = (int)strlen(a), lb = (int)strlen(b);
  int best = 0, best_i = 0;

  if (la == 0 || lb == 0) { strcpy(out, "NONE"); return; }
  if (la >= STR_MAX) la = STR_MAX - 1;
  if (lb >= STR_MAX) lb = STR_MAX - 1;

  for (int i = 0; i <= la; i++) dp[i][0] = 0;
  for (int j = 0; j <= lb; j++) dp[0][j] = 0;

  for (int i = 1; i <= la; i++)
  {
    for (int j = 1; j <= lb; j++)
    {
      if (a[i - 1] == b[j - 1])
      {
        dp[i][j] = (uint16_t)(dp[i - 1][j - 1] + 1);
        if (dp[i][j] > best)
        {
          best = dp[i][j];
          best_i = i;
        }
      }
      else
      {
        dp[i][j] = 0;
      }
    }
  }

  if (best == 0) { strcpy(out, "NONE"); return; }

  memcpy(out, a + best_i - best, best);
  out[best] = 0;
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

static void handle_line(const char *s)
{

  if (linenum == 0)
  {
    strncpy(str1, s, STR_MAX - 1); str1[STR_MAX - 1] = 0;
    linenum = 1;
#if DEBUG_ON
    printf("LINE1: %s\r\n", str1);
#endif
    return;
  }

  strncpy(str2, s, STR_MAX - 1); str2[STR_MAX - 1] = 0;
  linenum = 0;

  char out[STR_MAX];
  find_sub(str1, str2, out);

  comm_send((uint8_t *)out, (uint16_t)strlen(out));
  comm_send((uint8_t *)"\r\n", 2);

#if DEBUG_ON
  printf("LCS(%s, %s) = %s\r\n", str1, str2, out);
#endif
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
        handle_line(strbuf);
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
  HAL_UART_Receive_DMA(&huart1, rxbuf, BUF_SIZE);
  HAL_Delay(200);
  printf("\r\n=== hw3-2 最长公共子串 ===\r\n");
  printf("send two lines (<=32 chars each), end with \\n\r\n");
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
