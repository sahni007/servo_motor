#include "stm8s.h"
#include "app_config.h"
#include "board.h"
#include "fault_monitor.h"
#include "motor_control.h"
#include "motor_command.h"
#include "status_led.h"
#include "servo_input.h"
#include "v2_sensors.h"
#include "uart_log.h"
#include "stm8s_tim2.h"

/*******************************************************************************
 * @brief   Initializes firmware modules and runs the motor-control loop.
 *
 * @details Initializes the board, servo inputs, motor PWM, and fault monitor,
 *          enables interrupts, then continuously updates motor and LED state.
 *
 * @author  Varun Sahni
 * @date    2026-11-17
 *
 * @param   None.
 *
 * @return  int Does not return during normal operation.
 ******************************************************************************/
static uint16_t last_status_ticks = 0;
static uint32_t status_elapsed_ticks = 0;
static uint8_t previous_fault = 0;
static uint8_t previous_valid1 = 0;
static uint8_t previous_valid2 = 0;

static void print_status(const V2SensorData *sensor_data,
                         const MotorCommand *command1,
                         const MotorCommand *command2,
                         uint8_t fault_active)
{
    UartLog_WriteString("ST HW=");
    UartLog_WriteDecimal(sensor_data->hw_version_code);
    UartLog_WriteString(" T1mV=");
    UartLog_WriteDecimal(sensor_data->temp1_mv);
    UartLog_WriteString(" T2mV=");
    UartLog_WriteDecimal(sensor_data->temp2_mv);
    UartLog_WriteString(" S1=");
    UartLog_WriteDecimal(command1->valid);
    UartLog_WriteString(" S2=");
    UartLog_WriteDecimal(command2->valid);
    UartLog_WriteString(" FAULT=");
    UartLog_WriteDecimal(fault_active);
    UartLog_WriteString("\r\n");
}

int main(void)
{
    MotorCommand command1;
    MotorCommand command2;
    uint8_t fault_active;
    V2SensorData sensor_data;

    Board_Init();
    UartLog_Init();
    UartLog_WriteString("BOOT V2 bring-up\r\n");

    V2Sensors_Init();
    ServoInput_Init();
    MotorControl_Init();
    FaultMonitor_Init();
    rim();

    for (;;)
    {
        ServoInput_Read(&command1, &command2);
        V2Sensors_Read(&sensor_data);
        fault_active = FaultMonitor_Update();

        if (previous_valid1 != 0 && command1.valid == 0)
            UartLog_WriteString("ERR SERVO1 pulse invalid or stale\r\n");
        if (previous_valid2 != 0 && command2.valid == 0)
            UartLog_WriteString("ERR SERVO2 pulse invalid or stale\r\n");

        if (previous_fault == 0 && fault_active != 0)
            UartLog_WriteString("FAULT active: nFAULT/current condition detected\r\n");
        if (previous_fault != 0 && fault_active == 0)
            UartLog_WriteString("FAULT cleared\r\n");

        previous_valid1 = command1.valid;
        previous_valid2 = command2.valid;
        previous_fault = fault_active;

        {
            static uint8_t startup_logged = 0;
            uint16_t now_ticks = TIM2_GetCounter();
            uint16_t delta_ticks = (uint16_t)(now_ticks - last_status_ticks);

            last_status_ticks = now_ticks;
            status_elapsed_ticks += delta_ticks;

            if (startup_logged == 0)
            {
                startup_logged = 1;
                print_status(&sensor_data, &command1, &command2, fault_active);
            }
            else if (status_elapsed_ticks >= 125000UL)
            {
                status_elapsed_ticks -= 125000UL;
                print_status(&sensor_data, &command1, &command2, fault_active);
            }
        }

#if FAULT_SHUTDOWN
        if (fault_active)
        {
            command1.valid = 0;
            command1.direction = 0;
            command1.speed = 0;
            command2.valid = 0;
            command2.direction = 0;
            command2.speed = 0;
        }
#endif

        MotorControl_Apply(&command1, &command2);
        StatusLed_Update(fault_active);
    }
}
