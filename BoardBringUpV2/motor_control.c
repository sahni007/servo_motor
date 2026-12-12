#include "stm8s.h"
#include "stm8s_tim1.h"
#include "motor_control.h"

#define REG8(address) (*(volatile uint8_t *)(address))

#define GPIOC_ODR   REG8(0x500A)
#define GPIOD_ODR   REG8(0x500F)
#define GPIOF_ODR   REG8(0x5019)
#define MOTOR_SLEEP_MASK 0x10U
#define MOTOR1_DIR_MASK 0x04U
#define MOTOR2_DIR_MASK 0x08U

#define TIM2_CR1    REG8(0x5300)
#define TIM2_EGR    REG8(0x5306)
#define TIM2_CCMR1  REG8(0x5307)
#define TIM2_CCMR3  REG8(0x5309)
#define TIM2_CCER1  REG8(0x530A)
#define TIM2_CCER2  REG8(0x530B)
#define TIM2_PSCR   REG8(0x530E)
#define TIM2_ARRH   REG8(0x530F)
#define TIM2_ARRL   REG8(0x5310)
#define TIM2_CCR1H  REG8(0x5311)
#define TIM2_CCR1L  REG8(0x5312)
#define TIM2_CCR3H  REG8(0x5315)
#define TIM2_CCR3L  REG8(0x5316)

#define PWM_PERIOD_COUNTS 1000U
/* V2 note: OUT_PWM_1 is PC1/TIM1_CH1 and OUT_PWM_2 is PD2/TIM2_CH3.
 * This copied implementation still uses the original TIM2 channel 1 for
 * motor 1; correct it before using motor power. */

/* Output moves RAMP_STEP counts per 1 ms (125 TIM1 ticks): full reversal ~255 ms. */
#define RAMP_STEP           2
#define RAMP_INTERVAL_TICKS 125U
#define REVERSAL_DELAY_TICKS 2500U

static int16_t output1 = 0;
static int16_t output2 = 0;
static uint16_t last_ramp_ticks = 0;
static uint16_t output1_zero_ticks = 0;
static uint16_t output2_zero_ticks = 0;
static int8_t output1_last_direction = 0;
static int8_t output2_last_direction = 0;

/*******************************************************************************
 * @brief   Moves a motor output one step toward its target.
 *
 * @details Limits the rate of change so a direction reversal passes through
 *          zero gradually instead of switching instantly at full power.
 *
 * @param   current  Present signed output, -255 to 255.
 * @param   target   Requested signed output, -255 to 255.
 *
 * @return  int16_t Next signed output.
 ******************************************************************************/
static int16_t ramp_toward(int16_t current, int16_t target)
{
    if (target > current + RAMP_STEP)
        return (int16_t)(current + RAMP_STEP);
    if (target < current - RAMP_STEP)
        return (int16_t)(current - RAMP_STEP);
    return target;
}

static int16_t ramp_motor(int16_t current, int16_t target, uint16_t now,
                          uint16_t *zero_ticks, int8_t *last_direction)
{
    int16_t next;
    int8_t target_direction;

    if (current != 0)
    {
        *last_direction = (current > 0) ? 1 : -1;
        if (target == 0 || (target > 0) != (current > 0))
        {
            next = ramp_toward(current, 0);
            if (next == 0)
                *zero_ticks = now;
            return next;
        }
        return ramp_toward(current, target);
    }

    if (target == 0)
        return 0;

    target_direction = (target > 0) ? 1 : -1;
    if (target_direction != *last_direction &&
        (uint16_t)(now - *zero_ticks) < REVERSAL_DELAY_TICKS)
        return 0;

    *last_direction = target_direction;
    return ramp_toward(0, target);
}

/*******************************************************************************
 * @brief   Writes an 8-bit duty command to a TIM2 PWM channel.
 *
 * @details Scales the command to the configured period and writes the compare
 *          register for channel 1 or channel 3.
 *
 * @author  Varun Sahni
 * @date    2026-11-17
 *
 * @param   channel  TIM2 channel number: 1 selects channel 1; otherwise 3.
 * @param   value    PWM duty command from 0 to 255.
 *
 * @return  None.
 ******************************************************************************/
static void set_pwm(uint8_t channel, uint8_t value)
{
    uint16_t compare;

    compare = (uint16_t)(((uint32_t)PWM_PERIOD_COUNTS * value) / 255UL);
    if (channel == 1)
    {
        TIM2_CCR1H = (uint8_t)(compare >> 8);
        TIM2_CCR1L = (uint8_t)compare;
    }
    else
    {
        TIM2_CCR3H = (uint8_t)(compare >> 8);
        TIM2_CCR3L = (uint8_t)compare;
    }
}

/*******************************************************************************
 * @brief   Applies a signed PWM command to one motor.
 *
 * @details Sets the direction GPIO and updates its PWM channel. A zero
 *          command stops the motor.
 *
 * @author  Varun Sahni
 * @date    2026-11-17
 *
 * @param   direction_mask  GPIOC bit mask for the motor direction output.
 * @param   pwm_channel     TIM2 PWM channel used by the motor.
 * @param   command         Signed speed command from -255 to 255.
 *
 * @return  None.
 ******************************************************************************/
static void drive_motor(uint8_t direction_mask, uint8_t pwm_channel,
                        int16_t command)
{
    if (command > 0)
    {
        GPIOC_ODR |= direction_mask;
        set_pwm(pwm_channel, (uint8_t)(255U - (uint8_t)command));
    }
    else if (command < 0)
    {
        GPIOC_ODR &= (uint8_t)~direction_mask;
        set_pwm(pwm_channel, (uint8_t)(-command));
    }
    else
    {
        GPIOC_ODR &= (uint8_t)~direction_mask;
        set_pwm(pwm_channel, 0);
    }
}

/*******************************************************************************
 * @brief   Configures TIM2 channels 1 and 3 for motor PWM.
 *
 * @details Sets a 1000-count PWM period, initializes both compare registers
 *          to zero, enables PWM outputs, and starts the timer.
 *
 * @author  Varun Sahni
 * @date    2026-11-17
 *
 * @param   None.
 *
 * @return  None.
 ******************************************************************************/
void MotorControl_Init(void)
{
    TIM2_CR1 = 0x00;
    TIM2_CCER1 = 0x00;
    TIM2_CCER2 = 0x00;
    TIM2_CCMR1 = 0x68;
    TIM2_CCMR3 = 0x68;
    TIM2_PSCR = 0x00;
    TIM2_ARRH = 0x03;
    TIM2_ARRL = 0xE7;
    TIM2_CCR1H = 0x00;
    TIM2_CCR1L = 0x00;
    TIM2_CCR3H = 0x00;
    TIM2_CCR3L = 0x00;
    TIM2_EGR = 0x01;
    TIM2_CCER1 = 0x01;
    TIM2_CCER2 = 0x01;
    TIM2_CR1 = 0x81;
}

/*******************************************************************************
 * @brief   Applies elevon-style mixing to both motor commands.
 *
 * @details Combines the two signed input axes as sum and difference, then
 *          enables the driver only while both input commands are valid.
 *
 * @author  Varun Sahni
 * @date    2026-11-17
 *
 * @param   command1  First axis command from servo input 1.
 * @param   command2  Second axis command from servo input 2.
 *
 * @return  None.
 ******************************************************************************/
void MotorControl_Apply(const MotorCommand *command1,
                        const MotorCommand *command2)
{
    int16_t axis1;
    int16_t axis2;
    int16_t motor1;
    int16_t motor2;
    uint16_t max_command;
    uint16_t now;

    if (command1->valid && command2->valid)
    {
        axis1 = command1->direction * (int16_t)command1->speed;
        axis2 = command2->direction * (int16_t)command2->speed;
        motor1 = axis1 + axis2;
        motor2 = axis1 - axis2;

        max_command = (uint16_t)((motor1 < 0) ? -motor1 : motor1);
        if ((uint16_t)((motor2 < 0) ? -motor2 : motor2) > max_command)
            max_command = (uint16_t)((motor2 < 0) ? -motor2 : motor2);

        if (max_command > 255U)
        {
            motor1 = (int16_t)(((int32_t)motor1 * 255L) / max_command);
            motor2 = (int16_t)(((int32_t)motor2 * 255L) / max_command);
        }
    }
    else
    {
        /* Signal loss stops immediately, without ramping. */
        motor1 = 0;
        motor2 = 0;
        output1 = 0;
        output2 = 0;
    }

    now = TIM1_GetCounter();
    if ((uint16_t)(now - last_ramp_ticks) >= RAMP_INTERVAL_TICKS)
    {
        last_ramp_ticks = now;
        output1 = ramp_motor(output1, motor1, now, &output1_zero_ticks,
                             &output1_last_direction);
        output2 = ramp_motor(output2, motor2, now, &output2_zero_ticks,
                             &output2_last_direction);
    }

    drive_motor(MOTOR1_DIR_MASK, 1, output1);
    GPIOC_ODR &= (uint8_t)~MOTOR2_DIR_MASK;
    set_pwm(3, (uint8_t)((output2 >= 0) ? output2 : -output2));
    if (output2 > 0)
        GPIOC_ODR |= MOTOR2_DIR_MASK;

    if (command1->valid && command2->valid)
        GPIOF_ODR |= MOTOR_SLEEP_MASK;
    else
        GPIOF_ODR &= (uint8_t)~MOTOR_SLEEP_MASK;
}
