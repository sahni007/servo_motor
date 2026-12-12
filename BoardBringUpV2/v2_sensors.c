#include "stm8s.h"
#include "v2_sensors.h"

#define REG8(address) (*(volatile uint8_t *)(address))
#define GPIOA_IDR REG8(0x5001)

#define ADC1_CSR REG8(0x5400)
#define ADC1_CR1 REG8(0x5401)
#define ADC1_CR2 REG8(0x5402)
#define ADC1_CR3 REG8(0x5403)
#define ADC1_DRH REG8(0x5404)
#define ADC1_DRL REG8(0x5405)

#define HW_VERSION_1_MASK 0x02U
#define HW_VERSION_2_MASK 0x04U

static uint16_t analog_read(uint8_t channel)
{
    uint8_t high;
    uint8_t low;

    ADC1_CSR = channel & 0x0FU;
    ADC1_CR1 |= 0x01U;
    while ((ADC1_CSR & 0x80U) == 0U)
    {
    }

    high = ADC1_DRH;
    low = ADC1_DRL;
    return ((uint16_t)(high & 0x03U) << 8) | low;
}

void V2Sensors_Init(void)
{
    uint16_t delay;

    ADC1_CR1 = 0x10U;
    ADC1_CR2 = 0x08U;
    ADC1_CR3 = 0x00U;
    ADC1_CSR = 0x00U;
    ADC1_CR1 |= 0x01U;

    for (delay = 0; delay < 2000U; delay++)
    {
    }
}

void V2Sensors_Read(V2SensorData *data)
{
    uint8_t pa1;
    uint8_t pa2;

    pa1 = (GPIOA_IDR & HW_VERSION_1_MASK) != 0U;
    pa2 = (GPIOA_IDR & HW_VERSION_2_MASK) != 0U;
    data->hw_version_code = pa1 | (uint8_t)(pa2 << 1);

    data->temp1_counts = analog_read(3);
    data->temp2_counts = analog_read(2);
    data->temp1_mv = (uint16_t)(((uint32_t)data->temp1_counts * 3300UL)
                              / 1023UL);
    data->temp2_mv = (uint16_t)(((uint32_t)data->temp2_counts * 3300UL)
                              / 1023UL);
}
