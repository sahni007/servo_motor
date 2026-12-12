#include "stm8s.h"
#include "uart_log.h"

#define REG8(address) (*(volatile uint8_t *)(address))

#define UART1_SR   REG8(0x5230)
#define UART1_DR   REG8(0x5231)
#define UART1_BRR1 REG8(0x5232)
#define UART1_BRR2 REG8(0x5233)
#define UART1_CR1  REG8(0x5234)
#define UART1_CR2  REG8(0x5235)

void UartLog_Init(void)
{
    UART1_CR1 = 0x00;
    UART1_CR2 = 0x00;
    UART1_BRR1 = 0x08;
    UART1_BRR2 = 0x0A;
    UART1_CR2 = 0x08;
}

void UartLog_WriteChar(char value)
{
    while ((UART1_SR & 0x80) == 0)
    {
    }
    UART1_DR = (uint8_t)value;
}

void UartLog_WriteString(const char *text)
{
    while (*text != '\0')
    {
        UartLog_WriteChar(*text++);
    }
}

void UartLog_WriteDecimal(uint16_t value)
{
    char digits[5];
    uint8_t count = 0;

    if (value == 0)
    {
        UartLog_WriteChar('0');
        return;
    }

    while (value != 0)
    {
        digits[count++] = (char)('0' + (value % 10));
        value /= 10;
    }

    while (count != 0)
        UartLog_WriteChar(digits[--count]);
}

void UartLog_WriteHexByte(uint8_t value)
{
    static const char hex[] = "0123456789ABCDEF";

    UartLog_WriteChar(hex[(value >> 4) & 0x0F]);
    UartLog_WriteChar(hex[value & 0x0F]);
}
