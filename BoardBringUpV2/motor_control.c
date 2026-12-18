#include "stm8s.h"
#include "stm8s_tim1.h"
#include "board.h"
#include "motor_control.h"

#define REG8(address) (*(volatile uint8_t *)(address))

#define GPIOC_ODR   REG8(0x500A)
#define GPIOE_ODR   REG8(0x5014)
#define MOTOR_SLEEP_MASK 0x20U
#define MOTOR1_DIR_MASK 0x02U
#define MOTOR2_DIR_MASK 0x08U

#define PWM_PERIOD_COUNTS 255U

/* Output moves RAMP_STEP counts per 1 ms (125 TIM2 ticks): full reversal ~255 ms. */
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
 * @brief   Writes an 8-bit duty command to a TIM1 PWM channel.
 *
 * @details Writes the compare value for channel 2 (PC2) or channel 4 (PC4).
 *
 * @author  Varun Sahni
 * @date    2026-11-17
 *
 * @param   channel  TIM1 channel number: 2 selects channel 2; otherwise 4.
 * @param   value    PWM duty command from 0 to 255.
 *
 * @return  None.
 ******************************************************************************/
static void set_pwm(uint8_t channel, uint8_t value)
{
    if (channel == 2)
        TIM1_SetCompare2((uint16_t)value);
    else
        TIM1_SetCompare4((uint16_t)value);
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
 * @param   pwm_channel     TIM1 PWM channel used by the motor.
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
        set_pwm(pwm_channel, (uint8_t)command);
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
 * @brief   Configures TIM1 channels 2 and 4 for motor PWM.
 *
 * @details Sets the reference 256-count PWM period at 976.6 Hz and enables
 *          the active-high outputs on PC2 and PC4.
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
    TIM1_DeInit();
    TIM1_TimeBaseInit(63U, TIM1_COUNTERMODE_UP, PWM_PERIOD_COUNTS, 0U);
    TIM1_ARRPreloadConfig(ENABLE);
    TIM1_OC2Init(TIM1_OCMODE_PWM1, TIM1_OUTPUTSTATE_ENABLE,
                 TIM1_OUTPUTNSTATE_DISABLE, 0U, TIM1_OCPOLARITY_HIGH,
                 TIM1_OCNPOLARITY_HIGH, TIM1_OCIDLESTATE_RESET,
                 TIM1_OCNIDLESTATE_RESET);
    TIM1_OC4Init(TIM1_OCMODE_PWM1, TIM1_OUTPUTSTATE_ENABLE, 0U,
                 TIM1_OCPOLARITY_HIGH, TIM1_OCIDLESTATE_RESET);
    TIM1_OC2PreloadConfig(ENABLE);
    TIM1_OC4PreloadConfig(ENABLE);
    TIM1_CtrlPWMOutputs(ENABLE);
    TIM1_Cmd(ENABLE);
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

    now = Board_GetTicks();
    if ((uint16_t)(now - last_ramp_ticks) >= RAMP_INTERVAL_TICKS)
    {
        last_ramp_ticks = now;
        output1 = ramp_motor(output1, motor1, now, &output1_zero_ticks,
                             &output1_last_direction);
        output2 = ramp_motor(output2, motor2, now, &output2_zero_ticks,
                             &output2_last_direction);
    }

    drive_motor(MOTOR1_DIR_MASK, 2, output1);
    drive_motor(MOTOR2_DIR_MASK, 4, output2);

    if (command1->valid && command2->valid)
        GPIOE_ODR |= MOTOR_SLEEP_MASK;
    else
        GPIOE_ODR &= (uint8_t)~MOTOR_SLEEP_MASK;
}
