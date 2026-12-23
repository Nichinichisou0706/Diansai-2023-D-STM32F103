#ifndef __USART_APP_H
#define __USART_APP_H
#include "sys.h"

void USART1_AppInit(u32 baudrate);
void USART1_SendByte(u8 byte);
void USART1_SendBuffer(const u8 *buf, u16 len);
void USART1_SendString(const char *s);

#endif
