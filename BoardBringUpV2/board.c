#include "stm8s.h"
#include "stm8s_gpio.h"
#include "stm8s_tim1.h"
#include "board.h"

#define REG8(address) (*(volatile uint8_t *)(address))

#define CLK_CKDIVR REG8(0x50C6)

#define GPIOA_ODR  REG8(0x5000)
#define GPIOA_DDR  REG8(0x5002)
#define GPIOA_CR1  REG8(0x5003)
#define GPIOA_CR2  REG8(0x5004)

#define GPIOB_DDR  REG8(0x5007)
#define GPIOB_CR1  REG8(0x5008)
#define GPIOB_CR2  REG8(0x5009)

#define GPIOC_ODR  REG8(0x500A)
#define GPIOC_DDR  REG8(0x500C)
#define GPIOC_CR1  REG8(0x500D)
#define GPIOC_CR2  REG8(0x500E)

#define GPIOD_ODR  REG8(0x500F)
#define GPIOD_DDR  REG8(0x5011)
#define GPIOD_CR1  REG8(0x5012)
#define GPIOD_CR2  REG8(0x5013)

#define GPIOE_ODR  REG8(0x5014)
#define GPIOE_DDR  REG8(0x5016)
#define GPIOE_CR1  REG8(0x5017)
#define GPIOE_CR2  REG8(0x5018)

#define GPIOF_ODR  REG8(0x5019)
#define GPIOF_DDR  REG8(0x501B)
#define GPIOF_CR1  REG8(0x501C)
#define GPIOF_CR2  REG8(0x501D)

#define MOTOR1_DIR_MASK 0x04U
#define MOTOR2_DIR_MASK 0x08U
#define MOTOR_SLEEP_MASK 0x10U
#define LED1_MASK 0x80U

/*******************************************************************************
 * @brief   Selects the undivided 16 MHz HSI clock.
 *
 * @details Clears the CPU and peripheral clock prescalers in CLK_CKDIVR.
 *
 * @author  Varun Sahni
 * @date    2026-11-17
 *
 * @param   None.
 *
 * @return  None.
 ******************************************************************************/
static void clock_init(void)
{
    CLK_CKDIVR = 0x00;
}

/*******************************************************************************
 * @brief   Configures GPIO pins used by the firmware.
 *
 * @details Sets motor control and LED pins as outputs, servo pins as
 *          interrupt inputs, PWM pins as outputs, and sense pins as inputs.
 *
 * @author  Varun Sahni
 * @date    2026-11-17
 *
 * @param   None.
 *
 * @return  None.
 ******************************************************************************/
static void gpio_init(void)
{
    /* PA1/PA2 are hardware-version inputs. */
    GPIOA_DDR &= (uint8_t)~0x06U;
    GPIOA_CR1 |= 0x06U;
    GPIOA_CR2 &= (uint8_t)~0x06U;

    /* PC1 PWM1, PC2 motor1 phase, PC3 motor2 phase, PC4 INVERT, PC7 LED1. */
    GPIOC_DDR |= MOTOR1_DIR_MASK | LED1_MASK;
    GPIOC_CR1 |= MOTOR1_DIR_MASK | LED1_MASK;
    GPIOC_CR2 &= (uint8_t)~(MOTOR1_DIR_MASK | LED1_MASK);

    GPIOC_DDR |= 0x1EU;
    GPIOC_CR1 |= 0x1EU;
    GPIOC_CR2 &= (uint8_t)~0x1EU;

    /* PD5 is UART1 TX output and PD6 is UART1 RX input. */
    GPIOD_DDR |= 0x20U;
    GPIOD_CR1 |= 0x20U;
    GPIOD_CR2 &= (uint8_t)~0x20U;
    GPIOD_DDR &= (uint8_t)~0x40U;
    GPIOD_CR1 |= 0x40U;
    GPIOD_CR2 &= (uint8_t)~0x40U;

    /* PD2 PWM2 is an output. PD3 servo2 and PD4 servo1 are inputs. */
    GPIOD_DDR |= 0x04U;
    GPIOD_CR1 |= 0x04U;
    GPIOD_CR2 &= (uint8_t)~0x04U;
    GPIOD_DDR &= (uint8_t)~(0x08U | 0x10U);
    GPIOD_CR1 |= 0x08U | 0x10U;
    GPIOD_CR2 &= (uint8_t)~(0x08U | 0x10U);

    /* LED2=PD0 and LED3=PD7. */
    GPIOD_DDR |= 0x81U;
    GPIOD_CR1 |= 0x81U;
    GPIOD_CR2 &= (uint8_t)~0x81U;

    /* PB0-PB5 are fault, voltage, temperature, and current-sense inputs. */
    GPIOB_DDR &= (uint8_t)~0x3FU;
    GPIOB_CR1 |= 0x3FU;
    GPIOB_CR2 &= (uint8_t)~0x3FU;

    GPIOE_DDR &= (uint8_t)~0x20U;
    GPIOE_CR1 |= 0x20U;
    GPIOE_CR2 &= (uint8_t)~0x20U;

    /* nSLEEP is active low: keep both DRV8701 stages asleep at startup. */
    GPIOF_ODR &= (uint8_t)~MOTOR_SLEEP_MASK;
    GPIOF_DDR |= MOTOR_SLEEP_MASK;
    GPIOF_CR1 |= MOTOR_SLEEP_MASK;
    GPIOF_CR2 &= (uint8_t)~MOTOR_SLEEP_MASK;
}

/*******************************************************************************
 * @brief   Initializes the system clock, GPIO, and TIM1 timebase.
 *
 * @details Configures TIM1 with a 128:1 prescaler for an 8-microsecond
 *          counter tick used to timestamp servo pulses and elapsed time.
 *
 * @author  Varun Sahni
 * @date    2026-11-17
 *
 * @param   None.
 *
 * @return  None.
 ******************************************************************************/
void Board_Init(void)
{
    clock_init();
    gpio_init();
    TIM1_TimeBaseInit(127, TIM1_COUNTERMODE_UP, 0xFFFF, 0);
    TIM1_Cmd(ENABLE);
}
