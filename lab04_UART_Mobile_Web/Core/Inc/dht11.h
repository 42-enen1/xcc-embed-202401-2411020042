#ifndef __DHT11_H
#define __DHT11_H

#include "main.h"

#define DHT11       GPIO_PIN_13     /* PC13, onboard DHT11 data line */
#define GPIO_DHT11  GPIOC

#define DHT11_DQ_IN  PCin(13)       /* read PC13 input state */
#define DHT11_DQ_OUT PCout(13)      /* write PC13 output latch */

void DHT11_IO_OUT(void);
void DHT11_IO_IN(void);
uint8_t DHT11_Init(void);
void DHT11_Rst(void);
uint8_t DHT11_Check(void);
uint8_t DHT11_Read_Bit(void);
uint8_t DHT11_Read_Byte(void);
/* retval: 0 = valid frame, 1 = timeout / checksum error */
uint8_t DHT11_Read_Data(uint8_t *temp, uint8_t *humi);

#endif /* __DHT11_H */
