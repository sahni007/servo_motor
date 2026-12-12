#ifndef UART_LOG_H
#define UART_LOG_H

#include "stm8s.h"

void UartLog_Init(void);
void UartLog_WriteChar(char value);
void UartLog_WriteString(const char *text);
void UartLog_WriteDecimal(uint16_t value);
void UartLog_WriteHexByte(uint8_t value);

#endif
