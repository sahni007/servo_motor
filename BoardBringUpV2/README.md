# STM8 20A Dual Motor V2 Board Bring-Up Firmware

This folder is an isolated copy of the firmware from `../STMCode`. The original
`STMCode` sources are not modified. This README describes the copied code and
separates implemented behavior from V2 board pin assignments that still need
verification.

## Intended behavior

The firmware reads two RC servo pulse inputs, converts them into two reversible
axis commands, mixes them for differential motor control, applies output ramping,
monitors fault inputs, and updates a status LED.

The main loop in `main.c` performs these operations repeatedly:

1. Initialize the board, servo-input capture, motor PWM, and fault monitor.
2. Enable interrupts.
3. Read both servo inputs.
4. Update the fault state.
5. Apply the two motor commands.
6. Update the status LED.

Signal loss is handled by setting both motor commands to zero and disabling the
common driver enable. Fault shutdown is controlled by `FAULT_SHUTDOWN` in
`app_config.h`; it is disabled by default.

## V2 hardware-information and temperature sensors

The new `v2_sensors.c` module reads V2 hardware version and temperature nets:

- `HW_Ver_1`: PA1, hardware-version bit 0
- `HW_Ver_2`: PA2, hardware-version bit 1
- `TEMP_SEN_1`: PB3, ADC channel 3
- `TEMP_SEN_2`: PB2, ADC channel 2

`V2Sensors_Read()` stores a 2-bit hardware-version code and returns both
temperature-sensor values as 10-bit ADC counts and millivolts. Degree-Celsius
conversion is intentionally not included until the NTC beta and divider values
are confirmed from the assembled hardware.

## Module descriptions

### `main.c`

Initializes all modules and runs the continuous motor-control loop.

### `board.c`

Selects the undivided 16 MHz HSI clock, configures GPIO output/interrupt areas,
and starts TIM1 as an 8-microsecond timebase.

### `servo_input_v2.c`

Polls the V2 servo nets on PD3 and PD4 and captures their pulse widths with
TIM1. Measurements outside 800-2200 microseconds are invalid. This polling
bring-up implementation is separate from the original interrupt-based
`servo_input.c` module.

Each valid pulse is decoded around 1500 microseconds:

- 1000-1449 microseconds: reverse
- 1450-1550 microseconds: stopped/neutral
- 1551-2000 microseconds: forward

An input is also invalid when no recent pulse is available within the configured
30 ms stale-time limit.

### `motor_control.c`

Converts the two axes into differential motor targets:

```text
Motor 1 target = axis 1 + axis 2
Motor 2 target = axis 1 - axis 2
```

If either target exceeds 255, both targets are proportionally scaled to preserve
the mix ratio.

The motor outputs are ramped in 2-count steps approximately every 1 ms. On a
reversal or stop, the output ramps to zero and a reversing motor holds zero for
20 ms before starting in the new direction.

V2 hardware mapping:

- Motor 1 phase/direction: `PC2`, PWM: `PC1/TIM1_CH1`
- Motor 2 phase/direction: `PC3`, PWM: `PD2/TIM2_CH3`
- Shared sleep: `PF4/nSLeep`, active low
- Servo 1: `PD4/I/P_Signal_1`
- Servo 2: `PD3/I/P_Signal_2`

The copied source still contains the original TIM2 channel 1 setup for motor 1;
it must be replaced with TIM1 channel 1 generation for `PC1` before motor-power
bring-up.

`drive_motor()` sets the motor direction GPIO and PWM duty for one motor.
The common enable pin is set only while both servo inputs are valid.

### `fault_monitor.c`

Periodically checks the V2 fault nets and ADC current-sense channels every
20 ms. `nFAULT` is PB0 and `nFAULT_2` is PE5. `SO` is ADC channel 5 and `SO_2`
is ADC channel 4. A fault is confirmed after three consecutive bad readings.
Voltage sensing is present only behind `ENABLE_VSENSE_CHECK=0` and uses PB1
ADC channel 1 when enabled.

### `status_led.c`

Updates the V2 LED1 net on PC7 without a dedicated timer interrupt:

- Normal: 1000 ms on, 1000 ms off
- Fault: 100 ms on, 100 ms off

## Copied hardware assumptions

The V2 pin mapping is implemented in the new bring-up modules:

| Function | V2 net | MCU pin |
|---|---|---|
| Servo input 1 | `I/P_Signal_1` | PD4 |
| Servo input 2 | `I/P_Signal_2` | PD3 |
| Motor 1 phase/direction | `PH/IN1` | PC2 |
| Motor 1 PWM | `OUT_PWM_1` | PC1 / TIM1_CH1 |
| Motor 2 phase/direction | `PH/IN2` | PC3 |
| Motor 2 PWM | `OUT_PWM_2` | PD2 / TIM2_CH3 |
| Shared motor sleep | `nSLeep` | PF4 |
| Motor 1 fault | `nFAULT` | PB0 |
| Motor 2 fault | `nFAULT_2` | PE5 |
| Motor 1 current sense | `SO` | PB5 / ADC5 |
| Motor 2 current sense | `SO_2` | PB4 / ADC4 |
| Voltage sense | `VOLT_SEN` | PB1 / ADC1 |
| Temperature 1 | `TEMP_SEN_1` | PB3 / ADC3 |
| Temperature 2 | `TEMP_SEN_2` | PB2 / ADC2 |
| Hardware version 1 | `HW_Ver_1` | PA1 |
| Hardware version 2 | `HW_Ver_2` | PA2 |
| Status LEDs | `LED1`, `LED2`, `LED3` | PC7, PD0, PD7 |

V2 schematic reference: `../20A Dual Motor V2.pdf`.

The schematic identifies an STM8S005K6T6C and two DRV8701ERGER drivers.
It uses `PH/IN1` and `PH/IN2` for the driver direction/phase signals and
independent `nFAULT`, `nFAULT_2`, `SO`, and `SO_2` nets. These V2 connections
have not been implemented or verified in the copied source.

## Build requirements

This is intended for STVD with the Cosmic compiler and the STM8S Standard
Peripheral Library.

Before building for V2:

- Select the STM8S005K6T6C device configuration.
- Select the matching peripheral-library device headers and sources.
- Confirm TIM1, TIM2, GPIO, ADC, and EXTI register availability for the MCU package.
- Add `stm8s_gpio.c`, `stm8s_tim1.c`, and `stm8s_exti.c` if they are not already
  supplied by the project setup.

## UART serial logging

UART1 is configured for 115200 baud, 8-N-1 on PD5 TX and PD6 RX. The firmware
logs:

- Startup and hardware-version information
- Servo 1 or Servo 2 invalid/stale transitions
- Confirmed fault activation and recovery
- A 1-second status line containing hardware version, temperature millivolts,
  servo validity, and fault state

A status line has the following format:

```text
ST HW=0 T1mV=1650 T2mV=1650 S1=1 S2=1 FAULT=0
```

## Safe bring-up sequence

Do not connect motor power until the control signals are verified.

1. Disassemble or disable the copied motor-enable paths to keep outputs inactive.
2. Build against the correct STM8S005K6T6C target.
3. Verify MCU reset and status LED operation.
4. Verify both servo pulse inputs and neutral pulse widths.
5. Verify direction GPIO and PWM nets with a meter or logic analyzer.
6. Verify `nSLeep`, `nFAULT`, `nFAULT_2`, `SO`, and `SO_2` polarities.
7. Connect one low-power motor at a time and confirm direction.
8. Add full motor power only after all control and fault connections are confirmed.
