# MachineGuard

A DC motor monitoring and protection system on the **NUCLEO-H755ZI-Q** board, with **FreeRTOS on both cores**.
CENG507 – Embedded System Design, Fall 2026–2027.

**Team:** Roy Eid, Shatha Awarkeh, Charbel Makhoul

## What it does

The system measures the vibration, current, supply voltage and temperature of a small DC motor.
If a value is too high, it gives a warning. If it is critical, or if a sensor stops working, it stops the motor.
The motor starts again only after RESET and START.

| Core | Job |
|---|---|
| **Cortex-M4** | Reads the sensors and the joystick |
| **Cortex-M7** | Decides (state machine), controls the motor, shows the values on the OLED, writes the serial log |

The two cores exchange data through shared memory (SRAM4, `0x38000000`).

### States

`STOPPED` → `RUN_NORMAL` ↔ `RUN_WARNING` → `FAULT_LATCHED` → (reset) → `STOPPED`

### FreeRTOS tasks

| Core | Task | Priority | Job |
|---|---|---|---|
| M7 | MonitorTask | Above normal | State machine, motor, button, LEDs, buzzer |
| M7 | SensorTask | Normal | OLED display (the name comes from an early version) |
| M7 | LogTask | Low | Serial log |
| M7 | defaultTask | Normal | Created by STM32CubeMX, no work |
| M4 | MPU6050Task | Normal | Vibration, 100 times per second |
| M4 | INA219Task | Below normal | Current and voltage, 10 times per second |
| M4 | TemperatureTask | Low | LM35, 2 times per second |
| M4 | JoystickTask | Low | Joystick, 50 times per second |
| M4 | PublishTask | Low | Sends all values to the Cortex-M7, 10 times per second |

## Wiring

**Turn off all power before you change a wire. All GND pins must be connected together.**

| Part | Part pin | Board pin |
|---|---|---|
| OLED 1.3", SH1106 (I2C1) | SCK / SDA | PB8 / PB9 |
| MPU6500 (I2C4) | SCL / SDA | PF14 / PF15 |
| INA219 (I2C2) | SCL / SDA | PB10 / PB11 |
| LM35 | OUT, through a 10 kΩ resistor | A0 (PA3) |
| LM35 | +VS | 5V |
| Joystick KY-023 | +5V | **3V3** (never 5V) |
| Joystick KY-023 | VRy / VRx / SW | A1 (PC0) / A2 (PC3_C) / A3 (PB1) |
| Motor driver L9110S | A-1A (PWM) / A-1B | PF9 / PF7 |
| Start / stop / reset button | One side to GND | PF8 |
| LEDs green / yellow / red | Each with its own resistor to GND | D2 (PG14) / D3 (PE13) / D10 (PD14) |
| Buzzer | See the note in `CM7/Core/Src/main.c` | D11 (PB5) and D13 (PA5) |

The motor has its own 5 V supply. The INA219 is in this supply line, before the motor driver.

## Build and flash

Tools: STM32CubeIDE 2.3.0 (the project was created with STM32CubeMX 6.19.0 and STM32CubeH7 1.13.0).

1. Clone this repository.
2. STM32CubeIDE: **File → Import → General → Existing Projects into Workspace**, and choose the cloned folder.
   Turn on **Search for nested projects**, and select `MachineGuard_CM4` and `MachineGuard_CM7`.
3. Build `MachineGuard_CM4`, then `MachineGuard_CM7` (hammer button).
4. Connect the board with the ST-LINK USB cable.
5. Load both programs: make a debug configuration for `MachineGuard_CM7`, and add the CM4 `.elf` file in the
   **Startup** tab, so that both cores are programmed.
6. Press the black RESET button.

**Serial log:** 115200 baud, 8 data bits, no parity, 1 stop bit, on the ST-LINK virtual COM port.

## How to use it

| Control | What it does |
|---|---|
| Button | Start, stop, or reset after a fault |
| Joystick up / down | Motor power, 50 to 100 % in steps of 10 % |
| Joystick left / right | Next page on the OLED |
| Joystick press | Once: alarm quiet. Twice: back to 70 % |

## Protection

The limits are at the top of `CM7/Core/Src/main.c`. **They are test values. The final values will come from measurements.**

| Problem | Warning | Fault (motor off) |
|---|---|---|
| Vibration | Learned for each speed | Learned for each speed |
| Current | 400 mA | 700 mA |
| Motor disconnected | – | Under 20 mA for 1 s |
| Supply voltage | Under 4.7 V or over 5.5 V | Under 4.3 V or over 5.8 V for 0.3 s |
| Temperature | 45 °C | 60 °C for 1.5 s |
| Sensor or Cortex-M4 lost | – | Yes |

## Status

Work in progress. Still to do: tests of every fault on the real board, final limits, watchdog,
and the final stack, flash and RAM measurements.

## Third-party libraries

| Library | Version | Folder |
|---|---|---|
| FreeRTOS kernel (with the CMSIS-RTOS2 layer) | 10.6.2 | `Middlewares/Third_Party/FreeRTOS` |
| STM32H7xx HAL driver (STMicroelectronics) | 1.11.6 | `Drivers/STM32H7xx_HAL_Driver` |
| STM32H7xx Nucleo BSP (STMicroelectronics) | from STM32CubeH7 1.13.0 | `Drivers/BSP` |
| CMSIS (Arm, STMicroelectronics) | from STM32CubeH7 1.13.0 | `Drivers/CMSIS` |

Each library keeps its own license, see the license files in these folders.
