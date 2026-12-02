/**
  ******************************************************************************
  * @file    dht11.c
  * @brief   DHT11 bit-banging driver for PC13 (adapted from Chapter 17 project)
  *          - SysTick based delay_us / delay_ms
  *          - 40-bit frame receive with low-8-bit checksum validation
  ******************************************************************************
  */
#include "dht11.h"

/**
  * @brief  Microsecond delay derived from SysTick (168 MHz / 1 ms tick).
  */
void delay_us(uint32_t nus)
{
  uint32_t ticks;
  uint32_t told, tnow, tcnt = 0;
  uint32_t reload = SysTick->LOAD + 1u;

  ticks = nus * (SystemCoreClock / 1000000u);
  told = SysTick->VAL;
  while (1)
  {
    tnow = SysTick->VAL;
    if (tnow != told)
    {
      if (tnow < told)
      {
        tcnt += told - tnow;
      }
      else
      {
        tcnt += reload - tnow + told;
      }
      told = tnow;
      if (tcnt >= ticks)
      {
        break;
      }
    }
  }
}

/**
  * @brief  Millisecond delay built on delay_us().
  */
void delay_ms(uint32_t nms)
{
  uint32_t i;
  for (i = nms; i > 0u; i--)
  {
    delay_us(1000u);
  }
}

/**
  * @brief  Initialise PC13 as an idle-high open-drain-like pin.
  * @note   The caller (main loop) waits >= 2 s after power-on before the first read.
  * @retval 0 always; the presence of the sensor is checked by DHT11_Read_Data().
  */
uint8_t DHT11_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStructure;

  __HAL_RCC_GPIOC_CLK_ENABLE();

  GPIO_InitStructure.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStructure.Pin = DHT11;
  GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStructure.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIO_DHT11, &GPIO_InitStructure);

  DHT11_DQ_OUT = 1u;          /* release the bus */
  return 0u;
}

/**
  * @brief  Start signal: pull DQ low for >= 18 ms, then release for 20-40 us.
  */
void DHT11_Rst(void)
{
  DHT11_IO_OUT();
  DHT11_DQ_OUT = 0u;
  delay_ms(20u);
  DHT11_DQ_OUT = 1u;
  delay_us(30u);
}

/**
  * @brief  Wait for the sensor response (low then high).
  * @retval 0: response detected, 1: timeout (no sensor / paused CPU).
  */
uint8_t DHT11_Check(void)
{
  uint8_t retry = 0;

  DHT11_IO_IN();
  while (DHT11_DQ_IN && retry < 100u)   /* wait for the 80 us low pulse */
  {
    retry++;
    delay_us(1u);
  }
  if (retry >= 100u)
  {
    return 1u;
  }

  retry = 0;
  while (!DHT11_DQ_IN && retry < 100u)  /* wait for the 80 us high pulse */
  {
    retry++;
    delay_us(1u);
  }
  if (retry >= 100u)
  {
    return 1u;
  }
  return 0u;
}

/**
  * @brief  Read one bit: sample the line 40 us after the rising edge.
  */
uint8_t DHT11_Read_Bit(void)
{
  uint8_t retry = 0;

  while (DHT11_DQ_IN && retry < 100u)
  {
    retry++;
    delay_us(1u);
  }
  retry = 0;
  while (!DHT11_DQ_IN && retry < 100u)
  {
    retry++;
    delay_us(1u);
  }
  delay_us(40u);
  return DHT11_DQ_IN ? 1u : 0u;
}

/**
  * @brief  Read one byte, MSB first.
  */
uint8_t DHT11_Read_Byte(void)
{
  uint8_t i;
  uint8_t dat = 0;

  for (i = 0; i < 8u; i++)
  {
    dat <<= 1;
    dat |= DHT11_Read_Bit();
  }
  return dat;
}

/**
  * @brief  Read one complete DHT11 frame and verify its checksum.
  * @param  temp: 2 bytes, temp[0] = integer part, temp[1] = decimal part
  * @param  humi: 2 bytes, humi[0] = integer part, humi[1] = decimal part
  * @retval 0: valid frame, 1: timeout or checksum error
  * @note   Unlike the original Chapter 17 code, a bad checksum returns 1.
  *         On error the caller keeps the previous readings.
  */
uint8_t DHT11_Read_Data(uint8_t *temp, uint8_t *humi)
{
  uint8_t buf[5];
  uint8_t i;
  uint8_t sum;

  DHT11_Rst();
  if (DHT11_Check() != 0u)
  {
    return 1u;
  }

  for (i = 0; i < 5u; i++)
  {
    buf[i] = DHT11_Read_Byte();
  }

  sum = (uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]);
  if (sum != buf[4])
  {
    return 1u;                  /* checksum failure: do not update readings */
  }

  humi[0] = buf[0];
  humi[1] = buf[1];
  temp[0] = buf[2];
  temp[1] = buf[3];
  return 0u;
}

/**
  * @brief  Switch PC13 to push-pull output.
  */
void DHT11_IO_OUT(void)
{
  GPIO_InitTypeDef GPIO_InitStructure;

  GPIO_InitStructure.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStructure.Pin = DHT11;
  GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStructure.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIO_DHT11, &GPIO_InitStructure);
}

/**
  * @brief  Switch PC13 to input with pull-up (bus released).
  */
void DHT11_IO_IN(void)
{
  GPIO_InitTypeDef GPIO_InitStructure;

  GPIO_InitStructure.Mode = GPIO_MODE_INPUT;
  GPIO_InitStructure.Pin = DHT11;
  GPIO_InitStructure.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIO_DHT11, &GPIO_InitStructure);
}
