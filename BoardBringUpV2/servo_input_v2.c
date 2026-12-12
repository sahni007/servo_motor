#include "stm8s.h"
#include "stm8s_tim1.h"
#include "servo_input_v2.h"

#define REG8(address) (*(volatile uint8_t *)(address))
#define GPIOD_IDR REG8(0x5010)

#define SERVO1_MASK 0x10U
#define SERVO2_MASK 0x08U

#define PULSE_MIN_US 1000U
#define PULSE_MAX_US 2000U
#define NEUTRAL_US 1500U
#define DEADBAND_US 50U
#define VALID_MIN_US 800U
#define VALID_MAX_US 2200U
#define TIMEOUT_TICKS 3750U

static uint16_t pulse1_us;
static uint16_t pulse2_us;
static uint16_t pulse1_timestamp;
static uint16_t pulse2_timestamp;
static uint8_t servo1_was_high;
static uint8_t servo2_was_high;
static uint16_t servo1_rise;
static uint16_t servo2_rise;

static void decode_pulse(uint16_t pulse, MotorCommand *command)
{
    uint32_t scaled;

    command->valid = 0;
    command->direction = 0;
    command->speed = 0;

    if (pulse < VALID_MIN_US || pulse > VALID_MAX_US)
        return;

    command->valid = 1;
    if (pulse > NEUTRAL_US + DEADBAND_US)
    {
        scaled = ((uint32_t)(pulse - (NEUTRAL_US + DEADBAND_US)) * 255UL)
               / (PULSE_MAX_US - (NEUTRAL_US + DEADBAND_US));
        if (scaled > 255UL)
            scaled = 255UL;
        command->direction = 1;
        command->speed = (uint8_t)scaled;
    }
    else if (pulse < NEUTRAL_US - DEADBAND_US)
    {
        scaled = ((uint32_t)((NEUTRAL_US - DEADBAND_US) - pulse) * 255UL)
               / ((NEUTRAL_US - DEADBAND_US) - PULSE_MIN_US);
        if (scaled > 255UL)
            scaled = 255UL;
        command->direction = -1;
        command->speed = (uint8_t)scaled;
    }
}

void ServoInputV2_Init(void)
{
    servo1_was_high = (GPIOD_IDR & SERVO1_MASK) != 0U;
    servo2_was_high = (GPIOD_IDR & SERVO2_MASK) != 0U;
    pulse1_us = 0;
    pulse2_us = 0;
    pulse1_timestamp = TIM1_GetCounter();
    pulse2_timestamp = pulse1_timestamp;
}

void ServoInputV2_Read(MotorCommand *command1, MotorCommand *command2)
{
    uint8_t pins;
    uint8_t servo1_high;
    uint8_t servo2_high;
    uint16_t now;
    uint16_t width;

    pins = GPIOD_IDR;
    servo1_high = (pins & SERVO1_MASK) != 0U;
    servo2_high = (pins & SERVO2_MASK) != 0U;
    now = TIM1_GetCounter();

    if (servo1_high != servo1_was_high)
    {
        servo1_was_high = servo1_high;
        if (servo1_high)
        {
            servo1_rise = now;
        }
        else
        {
            width = (uint16_t)(now - servo1_rise);
            if (width <= TIMEOUT_TICKS)
            {
                pulse1_us = (uint16_t)(width << 3);
                pulse1_timestamp = now;
            }
        }
    }

    if (servo2_high != servo2_was_high)
    {
        servo2_was_high = servo2_high;
        if (servo2_high)
        {
            servo2_rise = now;
        }
        else
        {
            width = (uint16_t)(now - servo2_rise);
            if (width <= TIMEOUT_TICKS)
            {
                pulse2_us = (uint16_t)(width << 3);
                pulse2_timestamp = now;
            }
        }
    }

    decode_pulse(pulse1_us, command1);
    if ((uint16_t)(now - pulse1_timestamp) > 3750U)
        command1->valid = 0;

    decode_pulse(pulse2_us, command2);
    if ((uint16_t)(now - pulse2_timestamp) > 3750U)
        command2->valid = 0;
}
