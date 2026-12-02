/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    main.c
  * @brief   1103_UART_Mobile_Web: USART serial report + PC HTTP gateway + phone web monitor
  *          (STM32F407ZET6, HAL)
  *
  *          Base : Chapter 11 "1101 USARTLCD" (LCD / TIM6 / TIM7 / keys / USART1)
  *                 Chapter 17 DHT11 driver on PC13, kept from Lab06.
  *
  *          Uplink text frames (CR/LF terminated), parsed by the PC gateway:
  *            ENV,YYYY-MM-DD,Weekday,HH:MM:SS,T:tt.d,H:hh.h  valid DHT11 sample
  *            ERR,RETRY|ERROR,T:tt.d,H:hh.h                   sensor failure,
  *                                                             old values kept
  *            ACK,<cnt>      one cumulative-count answer per received byte
  *            TIME,OK,YYYY-MM-DD HH:MM:SS                     7-byte packet accepted
  *            TIME,INVALID                                    7-byte packet rejected
  *
  *          Downlink: 0xFF probe restores the packet boundary; the next 7
  *          bytes are [YY,MM,DD,WD,HH,MM,SS] and are validated BEFORE any
  *          state variable is updated.
  *
  *          USART1: PA9 TX / PA10 RX, 115200 8-N-1, no hardware flow control.
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "fsmc.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "string.h"
#include "lcd.h"
#include "dht11.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  uint8_t buf[64];
  volatile uint16_t head;   /* written only by the USART1 ISR */
  volatile uint16_t tail;   /* written only by the main loop */
} rx_ring_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RX_RING_SIZE      64u
#define PACKET_LEN        7u
#define PACKET_IDLE_MS    1000u   /* partial packet is dropped after 1 s idle */
#define DHT11_PERIOD_MS   2000u   /* >= 2 s between two communications */
#define DHT11_BOOT_MS     2000u   /* >= 2 s power-on wait */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static rx_ring_t s_ring;
static uint8_t s_rx_byte;

/* seven-segment display, kept from Chapter 11 */
uint16_t *SEG_ADDR = (uint16_t *)(0x68000000);
uint8_t smgduan[10] = {0xc0,0xf9,0xa4,0xb0,0x99,0x92,0x82,0xf8,0x80,0x90};
uint8_t smgwei[6]   = {0xfe,0xfd,0xfb,0xf7,0xef,0xdf};
uint8_t ShowBuff[6];

/* software clock: reset restores these initial values, no RTC backup */
static uint8_t year = 22, month = 5, day = 9, WeekIndex = 1;
static uint8_t hour = 9, minute = 30, second = 25;
static const char *WeekName[7] = {
  "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday"
};
static volatile uint8_t DateFresh = 1;
static uint32_t s_display_key = 0xFFFFFFFFu;

/* application protocol */
static uint8_t s_packet[PACKET_LEN];
static uint8_t s_packet_pos;
static uint32_t s_last_byte_tick;
static uint8_t s_ack;              /* 1..255,0,1...; independent of the packet */

/* DHT11 state */
static uint8_t s_temp, s_temp_dec, s_humi, s_humi_dec;
static uint8_t s_dht_status;       /* 0 WAIT, 1 OK, 2 RETRY, 3 ERROR */
static uint8_t s_dht_fail_streak;
static uint32_t s_dht_next_tick;
static uint8_t s_dht_data_fresh;
static uint32_t s_dht_ok_cnt, s_dht_fail_cnt;

/* pending uplink text frames (assembled and sent in the main loop) */
static uint8_t s_env_pending;
static uint8_t s_err_pending;
static uint8_t s_err_code;

static char s_text[40];
static char s_tx[64];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void App_RxIRQ(uint8_t b);
static int  Ring_Pop(uint8_t *p);
static uint8_t IsLeap(uint16_t y);
static uint8_t DaysInMonth(uint16_t y, uint8_t m);
static uint8_t PacketValid(const uint8_t *p);
static void PacketCommit(const uint8_t *p);
static void Uart_SendLine(const char *s);
static void App_ProcessRxByte(uint8_t b);
static void DHT11_Periodic(void);
static void LCD_RedrawDate(void);
static void LCD_RedrawTime(void);
static void LCD_RedrawDHT(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/** Store one byte received in the ISR. Parsing is never done in the ISR. */
static void App_RxIRQ(uint8_t b)
{
  uint16_t next = (uint16_t)((s_ring.head + 1u) % RX_RING_SIZE);
  if (next != s_ring.tail)        /* drop the byte if the ring is full */
  {
    s_ring.buf[s_ring.head] = b;
    s_ring.head = next;
  }
}

/** Pop one byte in the main loop. */
static int Ring_Pop(uint8_t *p)
{
  uint16_t t = s_ring.tail;

  if (t == s_ring.head)
  {
    return 0;
  }
  *p = s_ring.buf[t];
  s_ring.tail = (uint16_t)((t + 1u) % RX_RING_SIZE);
  return 1;
}

static uint8_t IsLeap(uint16_t y)
{
  return (uint8_t)(((y % 4u == 0u) && (y % 100u != 0u)) || (y % 400u == 0u));
}

static uint8_t DaysInMonth(uint16_t y, uint8_t m)
{
  static const uint8_t days[12] = {31,28,31,30,31,30,31,31,30,31,30,31};
  if (m < 1u || m > 12u)
  {
    return 0u;
  }
  if (m == 2u && IsLeap(y))
  {
    return 29u;
  }
  return days[m - 1u];
}

/**
  * Validate a complete 7-byte packet BEFORE writing any state variable.
  * Year byte 0..99 -> 2000..2099; weekday 1..7 -> Monday..Sunday.
  * The basic version does not derive the weekday from the date.
  */
static uint8_t PacketValid(const uint8_t *p)
{
  uint16_t y = (uint16_t)(2000u + p[0]);

  if (p[1] < 1u || p[1] > 12u)
  {
    return 0u;
  }
  if (p[2] < 1u || p[2] > DaysInMonth(y, p[1]))
  {
    return 0u;
  }
  if (p[3] < 1u || p[3] > 7u)
  {
    return 0u;                    /* never used as an array index when invalid */
  }
  if (p[4] > 23u || p[5] > 59u || p[6] > 59u)
  {
    return 0u;
  }
  return 1u;
}

/** Commit a valid packet atomically with respect to TIM6/TIM7/EXTI. */
static void PacketCommit(const uint8_t *p)
{
  __disable_irq();
  year = p[0];
  month = p[1];
  day = p[2];
  WeekIndex = p[3];
  hour = p[4];
  minute = p[5];
  second = p[6];
  __enable_irq();
  DateFresh = 1;
}

/** Send one completed text frame over USART1 (blocking, main loop only). */
static void Uart_SendLine(const char *s)
{
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 100u);
}

/**
  * Every received byte gets one cumulative-count ACK line, valid packet or
  * not. This ACK is NOT an echo of the input byte and NOT a "calibration OK"
  * flag. 0xFF is the host boundary probe: it resets the group alignment.
  */
static void App_ProcessRxByte(uint8_t b)
{
  s_ack++;                        /* 8-bit wrap: 255 -> 0 */
  (void)sprintf(s_tx, "ACK,%u\r\n", (unsigned int)s_ack);
  Uart_SendLine(s_tx);

  s_last_byte_tick = HAL_GetTick();

  if (b == 0xFFu)                 /* resync probe: discard partial group */
  {
    s_packet_pos = 0u;
    return;
  }

  s_packet[s_packet_pos++] = b;

  if (s_packet_pos >= PACKET_LEN)
  {
    s_packet_pos = 0;
    if (PacketValid(s_packet))
    {
      PacketCommit(s_packet);
      (void)sprintf(s_tx, "TIME,OK,%04d-%02d-%02d %02d:%02d:%02d\r\n",
                    2000u + year, month, day, hour, minute, second);
    }
    else
    {
      /* Invalid packet: state variables are untouched. */
      (void)sprintf(s_tx, "TIME,INVALID\r\n");
    }
    Uart_SendLine(s_tx);
  }
}

/**
  * DHT11 scheduling in the main loop.
  * The first read happens >= 2 s after power-on; the next read is scheduled
  * >= 2 s AFTER the previous communication has finished.
  * A single failure is marked RETRY (typical after a debugger CPU halt);
  * two or more consecutive failures are marked ERROR (standalone fault).
  */
static void DHT11_Periodic(void)
{
  uint8_t t[2] = {0}, h[2] = {0};
  uint8_t ret;

  if ((int32_t)(HAL_GetTick() - s_dht_next_tick) < 0)
  {
    return;
  }

  ret = DHT11_Read_Data(t, h);
  s_dht_next_tick = HAL_GetTick() + DHT11_PERIOD_MS;

  if (ret == 0u)
  {
    s_temp = t[0];
    s_temp_dec = (uint8_t)(t[1] & 0x7Fu);   /* bit7 is the sign bit */
    s_humi = h[0];
    s_humi_dec = h[1];
    s_dht_fail_streak = 0;
    s_dht_status = 1u;             /* OK */
    s_dht_ok_cnt++;
    s_env_pending = 1u;           /* one ENV frame for this valid sample */
  }
  else
  {
    s_dht_fail_streak++;
    s_dht_fail_cnt++;
    s_dht_status = (s_dht_fail_streak >= 2u) ? 3u : 2u;  /* ERROR / RETRY */
    s_err_code = s_dht_status;
    s_err_pending = 1u;           /* keep the last valid temperature/humidity */
  }
  s_dht_data_fresh = 1;
}

/* ---- LCD: top white, bottom blue, fixed positions and local refresh ------- */
static void LCD_RedrawDate(void)
{
  LCD_Fill(0, 100, (uint16_t)(lcddev.width - 1u), 116, WHITE);
  sprintf(s_text, "%04d-%02d-%02d  %s", 2000 + year, month, day,
          WeekName[WeekIndex - 1u]);
  LCD_PrintCenter(0, 100, (u8 *)s_text, BLUE, WHITE, 16, 0);
}

static void LCD_RedrawTime(void)
{
  sprintf(s_text, "%02d:%02d:%02d", hour, minute, second);
  LCD_ShowString(80, 64, (const u8 *)s_text, RED, GREEN, 32, 0);
}

static void LCD_RedrawDHT(void)
{
  const char *status;

  sprintf(s_text, "Temp: %2d.%d C    ", s_temp, s_temp_dec);
  LCD_Print(8, 120, (u8 *)s_text, WHITE, BLUE, 24, 0);
  sprintf(s_text, "Humi: %2d.%d %%RH  ", s_humi, s_humi_dec);
  LCD_Print(8, 144, (u8 *)s_text, WHITE, BLUE, 24, 0);

  switch (s_dht_status)
  {
    case 1u: status = "DHT11: OK";       break;
    case 2u: status = "DHT11: RETRY";    break;
    case 3u: status = "DHT11: ERROR";    break;
    default: status = "DHT11: WAIT";     break;
  }
  /* fixed width erases the tail of a previous, longer status string */
  sprintf(s_text, "%-16s", status);
  LCD_Print(8, 208, (u8 *)s_text, WHITE, BLUE, 16, 0);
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
  MX_FSMC_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  s_ring.head = 0;
  s_ring.tail = 0;
  s_packet_pos = 0;
  s_ack = 0;
  s_env_pending = 0;
  s_err_pending = 0;
  DHT11_Init();

  LCD_Init();
  LCD_Clear(WHITE);
  LCD_Fill(0, 118, (uint16_t)(lcddev.width - 1u),
           (uint16_t)(lcddev.height - 1u), BLUE);
  LCD_PrintCenter(0, 24, (u8 *)"USART Clock + DHT11 Monitor", BLUE, WHITE, 16, 0);
  LCD_RedrawTime();
  LCD_RedrawDate();
  LCD_RedrawDHT();

  HAL_TIM_Base_Start_IT(&htim6);       /* 1 s software clock */
  HAL_TIM_Base_Start_IT(&htim7);       /* digit scan */
  if (HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u) != HAL_OK)
  {
    Error_Handler();
  }

  s_dht_next_tick = HAL_GetTick() + DHT11_BOOT_MS;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint8_t b;
    uint32_t display_key;

    /* 1) Drain the RX ring: frame complete packets and send one ACK line. */
    while (Ring_Pop(&b) != 0)
    {
      App_ProcessRxByte(b);
    }

    /* 2) Drop an incomplete group after 1 s of silence so the next group
          is aligned again (useful after a mistyped / truncated packet). */
    if ((s_packet_pos != 0u) &&
        ((int32_t)(HAL_GetTick() - s_last_byte_tick) >= (int32_t)PACKET_IDLE_MS))
    {
      s_packet_pos = 0u;
    }

    /* 3) Date/weekday changed by a valid packet: local redraw only. */
    if (DateFresh != 0u)
    {
      DateFresh = 0u;
      LCD_RedrawDate();
    }

    /* 4) Redraw the clock and update the digit buffer only when it changes. */
    display_key = (uint32_t)second |
                  ((uint32_t)minute << 8) |
                  ((uint32_t)hour   << 16);
    if (display_key != s_display_key)
    {
      s_display_key = display_key;
      LCD_RedrawTime();
      ShowBuff[0] = (uint8_t)(hour / 10u);
      ShowBuff[1] = (uint8_t)(hour % 10u);
      ShowBuff[2] = (uint8_t)(minute / 10u);
      ShowBuff[3] = (uint8_t)(minute % 10u);
      ShowBuff[4] = (uint8_t)(second / 10u);
      ShowBuff[5] = (uint8_t)(second % 10u);
    }

    /* 5) Sample DHT11 no faster than every 2 s and refresh its panel. */
    DHT11_Periodic();
    if (s_dht_data_fresh != 0u)
    {
      s_dht_data_fresh = 0u;
      LCD_RedrawDHT();
    }

    /* 6) Uplink pending text frames: one ENV per valid sample, one ERR on
          failure. Local LCD/clock keep running even if the PC is offline. */
    if (s_env_pending != 0u)
    {
      s_env_pending = 0u;
      (void)sprintf(s_tx,
                    "ENV,%04d-%02d-%02d,%s,%02d:%02d:%02d,T:%d.%d,H:%d.%d\r\n",
                    2000u + year, month, day, WeekName[WeekIndex - 1u],
                    hour, minute, second,
                    s_temp, s_temp_dec, s_humi, s_humi_dec);
      Uart_SendLine(s_tx);
    }
    else if (s_err_pending != 0u)
    {
      const char *code = (s_err_code == 3u) ? "ERROR" : "RETRY";
      s_err_pending = 0u;
      (void)sprintf(s_tx, "ERR,%s,T:%d.%d,H:%d.%d\r\n",
                    code, s_temp, s_temp_dec, s_humi, s_humi_dec);
      Uart_SendLine(s_tx);
    }
    /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/** PE0/PE1/PE2: increase hour / minute / second respectively. */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  HAL_Delay(15);
  if (HAL_GPIO_ReadPin(GPIOE, GPIO_Pin) == GPIO_PIN_RESET)
  {
    __disable_irq();
    if (GPIO_Pin == GPIO_PIN_0)
    {
      if (++hour == 24u) hour = 0u;
    }
    if (GPIO_Pin == GPIO_PIN_1)
    {
      if (++minute == 60u) minute = 0u;
    }
    if (GPIO_Pin == GPIO_PIN_2)
    {
      if (++second == 60u) second = 0u;
    }
    __enable_irq();
  }
}

/**
  * TIM6: 1 s software clock. Midnight wraps the time only; the date set by
  * the PC is kept (basic-version boundary, no RTC / auto calendar).
  * TIM7: 1 ms six-digit scan.
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  static uint8_t FreshenIndex = 0;

  if (htim->Instance == TIM6)
  {
    if (++second == 60u)
    {
      second = 0u;
      if (++minute == 60u)
      {
        minute = 0u;
        if (++hour == 24u)
        {
          hour = 0u;              /* date intentionally NOT advanced */
        }
      }
    }
  }
  if (htim->Instance == TIM7)
  {
    if (FreshenIndex == 1u || FreshenIndex == 3u)
    {
      *SEG_ADDR = (uint16_t)((smgwei[FreshenIndex] << 8) +
                             (smgduan[ShowBuff[FreshenIndex]] & 0x7f));
    }
    else
    {
      *SEG_ADDR = (uint16_t)((smgwei[FreshenIndex] << 8) +
                             smgduan[ShowBuff[FreshenIndex]]);
    }
    if (++FreshenIndex == 6u)
    {
      FreshenIndex = 0;
    }
  }
}

/** Kept for optional printf() debugging; not used for the ACK protocol. */
int fputc(int ch, FILE *f)
{
  (void)f;
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1u, 1000u);
  return ch;
}

/** RX complete: only enqueue and re-arm; no parsing / blocking TX here. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    App_RxIRQ(s_rx_byte);
    (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
  }
}

/** Framing / overrun error: discard a partial group and restart reception. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    s_packet_pos = 0;
    (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
  }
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

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file name and the source line number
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
