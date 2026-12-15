/* USER CODE BEGIN Header */
/*
     第四次作业(全都在一起 )
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "dma.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define W25Q_ADDR   0x000000
#define CAN_ID_KEY  0x123
#define CAN_ID_TEMP 0x123
#define CAN_ID_MODE 0x200    /* 模式广播：data[0]=M0~M5 */
#define BLINK_MS    250
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint8_t  mo_shi = 0;      /* 0=菜单 1~5=对应作业 */
static uint8_t  deng_mo_shi = 0;    /* 0=常亮 1=2Hz闪 */
static uint32_t shan_shuo_ji_shi = 0;
static uint32_t shang_ci_shi_jian = 0;
static char     ming_ling_hang[32];
static uint8_t  hang_chang_du = 0;
static int16_t  wen_du_zhi = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void iic_init(void);
static void iic_start(void);
static void iic_stop(void);
static uint8_t iic_send_byte(uint8_t fa_song_zi_jie);
static uint8_t iic_read_byte(uint8_t ying_da);
static int16_t lm75_read_raw(void);
static void print_temp(int16_t yuan_shi_wen_du);
static uint32_t w25_read_id(void);
static void w25_erase_sector(uint32_t di_zhi);
static void w25_page_program(uint32_t di_zhi, uint8_t *huan_chong_qu, uint16_t chang_du);
static void w25_read(uint32_t di_zhi, uint8_t *huan_chong_qu, uint16_t chang_du);
static void can_setup(void);
static void can_send(uint32_t zhen_id, uint8_t *shu_ju, uint8_t chang_du);
static uint8_t can_recv(uint32_t *zhen_id, uint8_t *shu_ju, uint8_t *chang_du);
static void oled_init(void);
static void oled_clear(void);
static void oled_pos(uint8_t ye_hao, uint8_t lie_hao);
static void oled_cmd(uint8_t ming_ling);
static void oled_data(const uint8_t *huan_chong_qu, uint16_t chang_du);
static void oled_str(uint8_t ye_hao, uint8_t lie_hao, const char *zi_fu_chuan);
static void led_on(void);
static void led_off(void);
static uint8_t key_event(void);
static void show_menu(void);
static void enter_mode(uint8_t mo_shi_hao);
static void process_line(char *ming_ling_chuan);
static void apply_mode(uint8_t mo_shi_hao);
static uint8_t i2c_probe(uint8_t di_zhi);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ================= 软件 IIC（PB10=SDA, PB11=SCL） ================= */
static void iic_delay(void)
{
  /* 72MHz 下空转 60 下约 5us，IIC 速率约 50~100kHz */
  for (volatile int ji_shu = 0; ji_shu < 60; ji_shu++) { }
}

#define SDA_H()  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET)
#define SDA_L()  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET)
#define SCL_H()  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET)
#define SCL_L()  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_RESET)
#define SDA_IN() HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10)

static void iic_init(void)
{
  GPIO_InitTypeDef gpio_peizhi = {0};
  __HAL_RCC_GPIOB_CLK_ENABLE();
  gpio_peizhi.Pin = GPIO_PIN_10 | GPIO_PIN_11;
  gpio_peizhi.Mode = GPIO_MODE_OUTPUT_OD;   /*写 1 时释放总线，才能读从机应答 */
  gpio_peizhi.Pull = GPIO_PULLUP;
  gpio_peizhi.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &gpio_peizhi);
  SDA_H();
  SCL_H();
}

/* 起始条件SCL 高时 SDA 由高变低 */
static void iic_start(void)
{
  SDA_H(); SCL_H(); iic_delay();
  SDA_L(); iic_delay();
  SCL_L(); iic_delay();
}

/* 停止条件SCL 高时 SDA 由低变高 */
static void iic_stop(void)
{
  SCL_L(); SDA_L(); iic_delay();
  SCL_H(); iic_delay();
  SDA_H(); iic_delay();
}

/* 发一个字节，返回 1 表示从机应答了 */
static uint8_t iic_send_byte(uint8_t fa_song_zi_jie)
{
  for (uint8_t ji_shu = 0; ji_shu < 8; ji_shu++)
  {
    if (fa_song_zi_jie & 0x80) SDA_H(); else SDA_L();
    fa_song_zi_jie <<= 1;
    iic_delay();
    SCL_H(); iic_delay();
    SCL_L(); iic_delay();
  }
  SDA_H();                 /* 释放 SDA，让从机拉低表示 ACK */
  iic_delay();
  SCL_H(); iic_delay();
  uint8_t ying_da = (SDA_IN() == GPIO_PIN_RESET) ? 1 : 0;
  SCL_L(); iic_delay();
  return ying_da;
}

/* 读一个字节，ack=1 时回 ACK，最后一个字节回 NACK */
static uint8_t iic_read_byte(uint8_t ying_da)
{
  uint8_t du_qu_zhi = 0;
  SDA_H();
  for (uint8_t ji_shu = 0; ji_shu < 8; ji_shu++)
  {
    SCL_H(); iic_delay();
    du_qu_zhi <<= 1;
    if (SDA_IN() == GPIO_PIN_SET) du_qu_zhi |= 1;
    SCL_L(); iic_delay();
  }
  if (ying_da) SDA_L(); else SDA_H();
  iic_delay();
  SCL_H(); iic_delay();
  SCL_L(); iic_delay();
  SDA_H();
  return du_qu_zhi;
}

/*LM75A（I2C 地址 0x48）*/
#define LM75_ADDR 0x48

static int16_t lm75_read_raw(void)
{
  uint8_t gao_zi_jie, di_zi_jie;
  for (uint8_t chang_shi_ci_shu = 0; chang_shi_ci_shu < 3; chang_shi_ci_shu++)         /* 失败重试 3 次 */
  {
    iic_start();
    if (!iic_send_byte((LM75_ADDR << 1) | 0)) { iic_stop(); HAL_Delay(5); continue; }
    iic_send_byte(0x00);                 /* 温度寄存器 */
    iic_start();                         /* 重复起始 */
    if (!iic_send_byte((LM75_ADDR << 1) | 1)) { iic_stop(); HAL_Delay(5); continue; }
    gao_zi_jie = iic_read_byte(1);              /* 还要继续读给 ACK */
    di_zi_jie = iic_read_byte(0);              /* 最后一个字节给 NACK */
    iic_stop();
    int16_t yuan_shi_wen_du = (int16_t)((gao_zi_jie << 8) | di_zi_jie);
    return (int16_t)(yuan_shi_wen_du >> 5);
  }
  return 0;
}

/* raw 单位是 0.125°C */
static void print_temp(int16_t yuan_shi_wen_du)
{
  int32_t wen_du_qian_fen = (int32_t)yuan_shi_wen_du * 125;        /* 千分之一摄氏度 */
  const char *fu_hao = "";
  if (wen_du_qian_fen < 0) { fu_hao = "-"; wen_du_qian_fen = -wen_du_qian_fen; }
  printf("温度: %s%ld.%03ld C\r\n", fu_hao, (long)(wen_du_qian_fen / 1000), (long)(wen_du_qian_fen % 1000));
}

/* ================= W25Q64（SPI1：PA4=CS PA5=SCK PA6=MISO PA7=MOSI） ================= */
#define W25_CS_L() HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET)
#define W25_CS_H() HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET)

static uint8_t spi_txrx(uint8_t fa_song_zi_jie)
{
  uint8_t jie_shou_zi_jie = 0;
  HAL_SPI_TransmitReceive(&hspi1, &fa_song_zi_jie, &jie_shou_zi_jie, 1, 100);
  return jie_shou_zi_jie;
}

static uint32_t w25_read_id(void)
{
  W25_CS_L();
  spi_txrx(0x9F);
  uint32_t qi_jian_id = 0;
  qi_jian_id = (qi_jian_id << 8) | spi_txrx(0xFF);
  qi_jian_id = (qi_jian_id << 8) | spi_txrx(0xFF);
  qi_jian_id = (qi_jian_id << 8) | spi_txrx(0xFF);
  W25_CS_H();
  return qi_jian_id;               /* 正常是 0xEF4017 */
}

static uint8_t w25_read_status(void)
{
  W25_CS_L();
  spi_txrx(0x05);
  uint8_t zhuang_tai = spi_txrx(0xFF);
  W25_CS_H();
  return zhuang_tai;
}

static void w25_wait_busy(void)
{
  while (w25_read_status() & 0x01) { }   /* bit0=忙 */
}

static void w25_write_enable(void)
{
  W25_CS_L(); spi_txrx(0x06); W25_CS_H();
}

/* 擦 4KB 扇区，传扇区起始地址 */
static void w25_erase_sector(uint32_t di_zhi)
{
  w25_write_enable();
  W25_CS_L();
  spi_txrx(0x20);
  spi_txrx((uint8_t)(di_zhi >> 16));
  spi_txrx((uint8_t)(di_zhi >> 8));
  spi_txrx((uint8_t)di_zhi);
  W25_CS_H();
  w25_wait_busy();
}

/*一次最多 256 字节，不能跨页 */
static void w25_page_program(uint32_t di_zhi, uint8_t *huan_chong_qu, uint16_t chang_du)
{
  if (chang_du > 256) chang_du = 256;
  w25_write_enable();
  W25_CS_L();
  spi_txrx(0x02);
  spi_txrx((uint8_t)(di_zhi >> 16));
  spi_txrx((uint8_t)(di_zhi >> 8));
  spi_txrx((uint8_t)di_zhi);
  for (uint16_t ji_shu = 0; ji_shu < chang_du; ji_shu++) spi_txrx(huan_chong_qu[ji_shu]);
  W25_CS_H();
  w25_wait_busy();
}

static void w25_read(uint32_t di_zhi, uint8_t *huan_chong_qu, uint16_t chang_du)
{
  W25_CS_L();
  spi_txrx(0x03);
  spi_txrx((uint8_t)(di_zhi >> 16));
  spi_txrx((uint8_t)(di_zhi >> 8));
  spi_txrx((uint8_t)di_zhi);
  for (uint16_t ji_shu = 0; ji_shu < chang_du; ji_shu++) huan_chong_qu[ji_shu] = spi_txrx(0xFF);
  W25_CS_H();
}

/* ================= CAN ================= */
static void can_setup(void)
{
  CAN_FilterTypeDef lv_bo_qi;
  lv_bo_qi.FilterBank = 0;
  lv_bo_qi.FilterMode = CAN_FILTERMODE_IDMASK;
  lv_bo_qi.FilterScale = CAN_FILTERSCALE_32BIT;
  lv_bo_qi.FilterIdHigh = 0;         /* 全 0 + 掩码全 0 = 接收所有帧 */
  lv_bo_qi.FilterIdLow = 0;
  lv_bo_qi.FilterMaskIdHigh = 0;
  lv_bo_qi.FilterMaskIdLow = 0;
  lv_bo_qi.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  lv_bo_qi.FilterActivation = ENABLE;
  lv_bo_qi.SlaveStartFilterBank = 14;
  HAL_CAN_ConfigFilter(&hcan, &lv_bo_qi);
  HAL_CAN_Start(&hcan);
}

static void can_send(uint32_t zhen_id, uint8_t *shu_ju, uint8_t chang_du)
{
  CAN_TxHeaderTypeDef fa_song_tou;
  uint32_t you_xiang;
  fa_song_tou.StdId = zhen_id;
  fa_song_tou.ExtId = 0;
  fa_song_tou.IDE = CAN_ID_STD;
  fa_song_tou.RTR = CAN_RTR_DATA;
  fa_song_tou.DLC = chang_du;
  HAL_CAN_AddTxMessage(&hcan, &fa_song_tou, shu_ju, &you_xiang);
  while (HAL_CAN_IsTxMessagePending(&hcan, you_xiang)) { HAL_Delay(1); }
}

/* 轮询收一帧，收到返回 1 */
static uint8_t can_recv(uint32_t *zhen_id, uint8_t *shu_ju, uint8_t *chang_du)
{
  if (HAL_CAN_GetRxFifoFillLevel(&hcan, CAN_RX_FIFO0) == 0) return 0;
  CAN_RxHeaderTypeDef jie_shou_tou;
  if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &jie_shou_tou, shu_ju) != HAL_OK) return 0;
  *zhen_id = jie_shou_tou.StdId;
  *chang_du = jie_shou_tou.DLC;
  return 1;
}
#define OLED_ADDR 0x3C
static const uint8_t zi_ku[95][6] = {
  {0x00,0x00,0x00,0x00,0x00,0x00},  // ' '
  {0x00,0x00,0x5E,0x00,0x00,0x00},  // '!'
  {0x00,0x06,0x00,0x06,0x00,0x00},  // '"'
  {0x14,0x7E,0x14,0x3E,0x14,0x00},  // '#'
  {0x40,0x4E,0x7F,0x72,0x00,0x00},  // '$'
  {0x4E,0x2A,0x3C,0x54,0x72,0x00},  // '%'
  {0x30,0x5E,0x5A,0x74,0x50,0x00},  // '&'
  {0x00,0x00,0x06,0x00,0x00,0x00},  // '''
  {0x00,0x38,0xC6,0x01,0x00,0x00},  // '('
  {0x00,0x01,0xC6,0x38,0x00,0x00},  // ')'
  {0x00,0x0C,0x1E,0x0C,0x00,0x00},  // '*'
  {0x10,0x10,0x7C,0x10,0x10,0x00},  // '+'
  {0x00,0x00,0xC0,0x00,0x00,0x00},  // ','
  {0x00,0x10,0x10,0x10,0x00,0x00},  // '-'
  {0x00,0x00,0x40,0x00,0x00,0x00},  // '.'
  {0x00,0xC0,0x18,0x06,0x00,0x00},  // '/'
  {0x18,0x76,0x5A,0x6E,0x18,0x00},  // '0'
  {0x00,0x46,0x7E,0x40,0x00,0x00},  // '1'
  {0x00,0x66,0x52,0x4E,0x40,0x00},  // '2'
  {0x00,0x4A,0x4A,0x7E,0x00,0x00},  // '3'
  {0x30,0x28,0x26,0x7E,0x20,0x00},  // '4'
  {0x00,0x4E,0x4A,0x3A,0x00,0x00},  // '5'
  {0x00,0x7C,0x4A,0x7A,0x10,0x00},  // '6'
  {0x02,0x42,0x32,0x0E,0x00,0x00},  // '7'
  {0x20,0x7E,0x4A,0x7E,0x00,0x00},  // '8'
  {0x0C,0x5E,0x52,0x3E,0x00,0x00},  // '9'
  {0x00,0x00,0x48,0x00,0x00,0x00},  // ':'
  {0x00,0x00,0xC8,0x00,0x00,0x00},  // ';'
  {0x00,0x10,0x28,0x44,0x00,0x00},  // '<'
  {0x00,0x28,0x28,0x28,0x00,0x00},  // '='
  {0x00,0x44,0x28,0x10,0x00,0x00},  // '>'
  {0x00,0x02,0x52,0x1C,0x00,0x00},  // '?'
  {0xF8,0x74,0x4A,0x7A,0x3C,0x00},  // '@'
  {0x60,0x3C,0x22,0x3C,0x60,0x00},  // 'A'
  {0x00,0x7E,0x4A,0x7E,0x00,0x00},  // 'B'
  {0x18,0x66,0x42,0x42,0x00,0x00},  // 'C'
  {0x7E,0x42,0x42,0x66,0x18,0x00},  // 'D'
  {0x00,0x7E,0x4A,0x4A,0x00,0x00},  // 'E'
  {0x00,0x7E,0x0A,0x0A,0x00,0x00},  // 'F'
  {0x18,0x66,0x4A,0x4A,0x38,0x00},  // 'G'
  {0x7E,0x08,0x08,0x08,0x7E,0x00},  // 'H'
  {0x00,0x42,0x7E,0x42,0x00,0x00},  // 'I'
  {0x00,0x42,0x42,0x3E,0x00,0x00},  // 'J'
  {0x00,0x7E,0x38,0x42,0x00,0x00},  // 'K'
  {0x00,0x7E,0x40,0x40,0x00,0x00},  // 'L'
  {0x7E,0x06,0x10,0x06,0x7E,0x00},  // 'M'
  {0x7E,0x06,0x18,0x60,0x7E,0x00},  // 'N'
  {0x3C,0x66,0x42,0x66,0x1C,0x00},  // 'O'
  {0x00,0x7E,0x12,0x1E,0x00,0x00},  // 'P'
  {0x3C,0x66,0xC2,0x66,0x1C,0x00},  // 'Q'
  {0x00,0x7E,0x12,0x7E,0x00,0x00},  // 'R'
  {0x40,0x4E,0x4A,0x72,0x00,0x00},  // 'S'
  {0x02,0x02,0x7E,0x02,0x02,0x00},  // 'T'
  {0x3E,0x60,0x40,0x60,0x1E,0x00},  // 'U'
  {0x06,0x38,0x60,0x38,0x06,0x00},  // 'V'
  {0x7E,0x60,0x18,0x60,0x3E,0x00},  // 'W'
  {0x42,0x26,0x18,0x66,0x40,0x00},  // 'X'
  {0x02,0x0C,0x70,0x0C,0x02,0x00},  // 'Y'
  {0x02,0x62,0x4A,0x46,0x40,0x00},  // 'Z'
  {0x00,0xFE,0x02,0x02,0x00,0x00},  // '['
  {0x00,0x06,0x18,0xC0,0x00,0x00},  // '\'
  {0x00,0x02,0x02,0xFE,0x00,0x00},  // ']'
  {0x00,0x0C,0x02,0x0C,0x00,0x00},  // '^'
  {0x00,0x00,0x00,0x00,0x00,0x00},  // '_'
  {0x00,0x01,0x02,0x00,0x00,0x00},  // '`'
  {0x00,0x68,0x68,0x78,0x00,0x00},  // 'a'
  {0x00,0x7E,0x48,0x78,0x00,0x00},  // 'b'
  {0x00,0x78,0x48,0x48,0x00,0x00},  // 'c'
  {0x20,0x78,0x48,0x7E,0x00,0x00},  // 'd'
  {0x00,0x78,0x58,0x58,0x00,0x00},  // 'e'
  {0x08,0x08,0x7E,0x0A,0x0A,0x00},  // 'f'
  {0x00,0xF8,0xA8,0xB8,0x08,0x00},  // 'g'
  {0x00,0x7E,0x08,0x78,0x00,0x00},  // 'h'
  {0x00,0x48,0x7A,0x40,0x00,0x00},  // 'i'
  {0x00,0x08,0x08,0xFA,0x00,0x00},  // 'j'
  {0x00,0x7E,0x30,0x48,0x00,0x00},  // 'k'
  {0x00,0x42,0x7E,0x40,0x00,0x00},  // 'l'
  {0x78,0x08,0x78,0x08,0x70,0x00},  // 'm'
  {0x00,0x78,0x08,0x78,0x00,0x00},  // 'n'
  {0x30,0x48,0x48,0x78,0x30,0x00},  // 'o'
  {0x00,0xF8,0x48,0x78,0x00,0x00},  // 'p'
  {0x20,0x58,0x48,0xF8,0x00,0x00},  // 'q'
  {0x00,0x78,0x08,0x08,0x10,0x00},  // 'r'
  {0x00,0x58,0x48,0x68,0x00,0x00},  // 's'
  {0x08,0x3C,0x48,0x48,0x00,0x00},  // 't'
  {0x00,0x78,0x40,0x78,0x00,0x00},  // 'u'
  {0x08,0x30,0x40,0x30,0x00,0x00},  // 'v'
  {0x38,0x40,0x10,0x40,0x18,0x00},  // 'w'
  {0x00,0x48,0x30,0x48,0x00,0x00},  // 'x'
  {0x08,0x30,0xC0,0x10,0x00,0x00},  // 'y'
  {0x00,0x48,0x48,0x48,0x00,0x00},  // 'z'
  {0x00,0x10,0xEE,0x02,0x00,0x00},  // '{'
  {0x00,0x00,0xFF,0x00,0x00,0x00},  // '|'
  {0x00,0x02,0xEE,0x10,0x00,0x00},  // '}'
  {0x20,0x10,0x30,0x20,0x10,0x00},  // '~'
};

static void oled_cmd(uint8_t ming_ling)
{
  iic_start();
  iic_send_byte((OLED_ADDR << 1) | 0);
  iic_send_byte(0x00);       /*0x00=命令 */
  iic_send_byte(ming_ling);
  iic_stop();
}

/* 连续写数据*/
static void oled_data(const uint8_t *huan_chong_qu, uint16_t chang_du)
{
  iic_start();
  iic_send_byte((OLED_ADDR << 1) | 0);
  iic_send_byte(0x40);
  for (uint16_t ji_shu = 0; ji_shu < chang_du; ji_shu++) iic_send_byte(huan_chong_qu[ji_shu]);
  iic_stop();
}

static void oled_pos(uint8_t ye_hao, uint8_t lie_hao)
{
  oled_cmd(0xB0 | ye_hao);                 /* 页地址 0~7 */
  oled_cmd(0x00 | (lie_hao & 0x0F));         /* 列低 4 位 */
  oled_cmd(0x10 | (lie_hao >> 4));           /* 列高 4 位 */
}

static void oled_clear(void)
{
  static uint8_t quan_ling[128];
  for (uint8_t ye_hao = 0; ye_hao < 8; ye_hao++)
  {
    oled_pos(ye_hao, 0);
    oled_data(quan_ling, 128);
  }
}

static void oled_init(void)
{
  static const uint8_t chu_shi_hua_ming_ling[] = {
    0xAE,             /* 关显示 */
    0x20, 0x00,       /* 水平寻址 */
    0xB0, 0xC8, 0x00, 0x10, 0x40,
    0x81, 0xFF,       /* 对比度 */
    0xA1, 0xA6,       /* 段重映射、正常显示 */
    0xA8, 0x3F,       /* 64 行 */
    0xA4,
    0xD3, 0x00,
    0xD5, 0x80,       /* 时钟分频 */
    0xD9, 0xF1,
    0xDA, 0x12,       /* 引脚配置 */
    0xDB, 0x20,
    0x8D, 0x14,       /* 开电荷泵 */
    0xAF              /* 开显示 */
  };
  HAL_Delay(100);
  for (uint16_t ji_shu = 0; ji_shu < sizeof(chu_shi_hua_ming_ling); ji_shu++) oled_cmd(chu_shi_hua_ming_ling[ji_shu]);
  oled_clear();
}

static void oled_str(uint8_t ye_hao, uint8_t lie_hao, const char *zi_fu_chuan)
{
  oled_pos(ye_hao, lie_hao);
  while (*zi_fu_chuan)
  {
    uint8_t zi_fu = (uint8_t)*zi_fu_chuan++;
    if (zi_fu < 0x20 || zi_fu > 0x7E) zi_fu = ' ';
    oled_data(zi_ku[zi_fu - 0x20], 6);
  }
}

/*按键(PB0) 与 LED(PC13)*/
static void led_on(void)  { HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET); }
static void led_off(void) { HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET); }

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

/*模式切换

这个不知道为什么VOFA显示的时候 会出现一部分乱码 */
static void show_menu(void)
{
  printf("\r\n================ hw4 综合工程 ================\r\n");
  printf("M0 显示本菜单\r\n");
  printf("M1 作业1  LM75A 读温度\r\n");
  printf("M2 作业2  W25Q64 读写（数字=写, R=读回）\r\n");
  printf("M3 作业3  CAN 按键控灯（双板）\r\n");
  printf("M4 进阶   板A 温度->CAN\r\n");
  printf("M5 进阶   板B CAN->OLED\r\n");
  printf("=======================OvO====================\r\n");
}

static void enter_mode(uint8_t mo_shi_hao)
{
  mo_shi = mo_shi_hao;
  shang_ci_shi_jian = HAL_GetTick();
  hang_chang_du = 0;

  if (mo_shi_hao == 0) { led_off(); show_menu(); }
  else if (mo_shi_hao == 1)
  {
    printf("\r\nM1：LM75A 温度\r\n");
  }
  else if (mo_shi_hao == 2)
  {
    printf("\r\n模式 M2：W25Q64\r\n");
    printf("W25Q64 ID = %06lX\r\n", (unsigned long)w25_read_id());
    uint32_t du_chu_zhi = 0;
    w25_read(W25Q_ADDR, (uint8_t *)&du_chu_zhi, 4);
    printf("上电读到: %lu\r\n", (unsigned long)du_chu_zhi);
  }
  else if (mo_shi_hao == 3)
  {
    deng_mo_shi = 0;
    led_on();
    printf("\r\n模式 M3：CAN 按键灯\r\n");
  }
  else if (mo_shi_hao == 4)
  {
    printf("\r\n模式 M4：进阶板A 温度->CAN\r\n");
  }
  else if (mo_shi_hao == 5)
  {
    printf("\r\n模式 M5：进阶板B CAN->OLED\r\n");
  }

  if (mo_shi_hao != 0)
  {
    oled_clear();
    char wen_zi_huan_chong[20];
    snprintf(wen_zi_huan_chong, sizeof(wen_zi_huan_chong), "MODE %u", mo_shi_hao);
    oled_str(0, 0, wen_zi_huan_chong);
  }
}

static uint8_t i2c_probe(uint8_t di_zhi)
{
  iic_start();
  uint8_t ying_da = iic_send_byte((uint8_t)(di_zhi << 1));
  iic_stop();
  return ying_da;
}

static void apply_mode(uint8_t mo_shi_hao)
{
  if (mo_shi_hao == 4)
  {
    if (i2c_probe(0x48)) enter_mode(4);        
    else if (i2c_probe(0x3C)) enter_mode(5);   
    else enter_mode(4);
  }
  else
  {
    enter_mode(mo_shi_hao);
  }
}

static void process_line(char *ming_ling_chuan)
{
  if ((ming_ling_chuan[0] == 'M' || ming_ling_chuan[0] == 'm') && ming_ling_chuan[1] >= '0' && ming_ling_chuan[1] <= '5')
  {
    uint8_t mo_shi_hao = (uint8_t)(ming_ling_chuan[1] - '0');
    apply_mode(mo_shi_hao);
    can_send(CAN_ID_MODE, &mo_shi_hao, 1);   /* 一起进模式 */
    return;
  }

  if (mo_shi == 2)
  {
    if (ming_ling_chuan[0] == 'R' || ming_ling_chuan[0] == 'r')
    {
      uint32_t du_chu_zhi = 0;
      w25_read(W25Q_ADDR, (uint8_t *)&du_chu_zhi, 4);
      printf("读回: %lu\r\n", (unsigned long)du_chu_zhi);
    }
    else if ((ming_ling_chuan[0] >= '0' && ming_ling_chuan[0] <= '9') || ming_ling_chuan[0] == '-')
    {
      uint32_t du_chu_zhi = (uint32_t)strtoul(ming_ling_chuan, 0, 10);
      w25_erase_sector(W25Q_ADDR);
      w25_page_program(W25Q_ADDR, (uint8_t *)&du_chu_zhi, 4);
      printf("已写入: %lu\r\n", (unsigned long)du_chu_zhi);
    }
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  iic_init();
  can_setup();
  oled_init();
  HAL_Delay(200);
  enter_mode(0);
/* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint8_t shou_dao_zi_jie;
    if (HAL_UART_Receive(&huart1, &shou_dao_zi_jie, 1, 2) == HAL_OK)
    {
      if (shou_dao_zi_jie == '\r' || shou_dao_zi_jie == '\n')
      {
        if (hang_chang_du > 0)
        {
          ming_ling_hang[hang_chang_du] = 0;
          hang_chang_du = 0;
          process_line(ming_ling_hang);
        }
      }
      else if (hang_chang_du < sizeof(ming_ling_hang) - 1)
      {
        ming_ling_hang[hang_chang_du++] = (char)shou_dao_zi_jie;
      }
    }

    uint32_t dang_qian_shi_jian = HAL_GetTick();

    if (mo_shi!=3 && mo_shi!=5)
    {
      uint32_t zhen_id = 0; uint8_t shu_ju[8]; uint8_t chang_du = 0;
      if (can_recv(&zhen_id, shu_ju, &chang_du))
      {
        if (zhen_id == CAN_ID_MODE && chang_du >= 1 && shu_ju[0] <= 5)
        {
          printf("CAN 收到模式指令 M%u\r\n", (unsigned)shu_ju[0]);
          apply_mode(shu_ju[0]);
        }
      }
    }

    if (mo_shi == 1)
    {
      if ((dang_qian_shi_jian - shang_ci_shi_jian) >= 500)
      {
        shang_ci_shi_jian = dang_qian_shi_jian;
        wen_du_zhi = lm75_read_raw();
        print_temp(wen_du_zhi);
      }
    }
    /* ---- M3：CAN 按键控灯 ---- */
    else if (mo_shi == 3)
    {
      if (key_event())
      {
        uint8_t shu_ju[1] = { 0x01 };
        printf("KEY 按下，发帧\r\n");
        can_send(CAN_ID_KEY, shu_ju, 1);
      }

      uint32_t zhen_id = 0; uint8_t shu_ju[8]; uint8_t chang_du = 0;
      if (can_recv(&zhen_id, shu_ju, &chang_du))
      {
        if (zhen_id == CAN_ID_MODE && chang_du >= 1 && shu_ju[0] <= 5)
        {
          printf("CAN 收到模式指令 M%u\r\n", (unsigned)shu_ju[0]);
          apply_mode(shu_ju[0]);
        }
        else if (zhen_id == CAN_ID_KEY)
        {
          printf("收到帧，切 LED 模式\r\n");
          deng_mo_shi = (uint8_t)!deng_mo_shi;
          shan_shuo_ji_shi = HAL_GetTick();
        }
      }

      if (deng_mo_shi == 0)
      {
        led_on();
      }
      else if ((HAL_GetTick() - shan_shuo_ji_shi) >= BLINK_MS)
      {
        shan_shuo_ji_shi = HAL_GetTick();
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      }
    }
    /* ---- M4：进阶板A 温度->CAN ---- */
    else if (mo_shi == 4)
    {
      if ((dang_qian_shi_jian - shang_ci_shi_jian) >= 500)
      {
        shang_ci_shi_jian = dang_qian_shi_jian;
        wen_du_zhi = lm75_read_raw();
        print_temp(wen_du_zhi);
        uint8_t shu_ju[2];
        shu_ju[0] = (uint8_t)(wen_du_zhi & 0xFF);
        shu_ju[1] = (uint8_t)((wen_du_zhi >> 8) & 0xFF);
        can_send(CAN_ID_TEMP, shu_ju, 2);
      }
    }
    /* ---- M5：进阶板B CAN->OLED ---- */
    else if (mo_shi == 5)
    {
      uint32_t zhen_id = 0; uint8_t shu_ju[8]; uint8_t chang_du = 0;
      if (can_recv(&zhen_id, shu_ju, &chang_du))
      {
        if (zhen_id == CAN_ID_MODE && chang_du >= 1 && shu_ju[0] <= 5)
        {
          printf("CAN 收到模式指令 M%u\r\n", (unsigned)shu_ju[0]);
          apply_mode(shu_ju[0]);
        }
        else if (zhen_id == CAN_ID_TEMP && chang_du >= 2)
        {
          wen_du_zhi = (int16_t)((shu_ju[1] << 8) | shu_ju[0]);
          int32_t wen_du_qian_fen = (int32_t)wen_du_zhi * 125;
          const char *fu_hao = "";
          if (wen_du_qian_fen < 0) { fu_hao = "-"; wen_du_qian_fen = -wen_du_qian_fen; }
          char wen_zi_huan_chong[20];
          snprintf(wen_zi_huan_chong, sizeof(wen_zi_huan_chong), "Temp: %s%ld.%03ld C", fu_hao, (long)(wen_du_qian_fen / 1000), (long)(wen_du_qian_fen % 1000));
          oled_clear();
          oled_str(1, 0, wen_zi_huan_chong);
        }
      }
    }
  }
/* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
int fputc(int fa_song_zi_jie, FILE *wen_jian)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&fa_song_zi_jie, 1, 20);
  return fa_song_zi_jie;
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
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
void assert_failed(uint8_t *file, uint32_t ming_ling_hang)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
