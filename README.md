# MachineGuard

**Real-time DC motor monitoring and protection on a dual-core STM32H755, with FreeRTOS on both cores.**

![MCU](https://img.shields.io/badge/MCU-STM32H755ZI-03234B?logo=stmicroelectronics&logoColor=white)
![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS%2010.6.2-2E8B57)
![Language](https://img.shields.io/badge/language-C-00599C)
![IDE](https://img.shields.io/badge/IDE-STM32CubeIDE%202.3.0-0A7BBB)
![Status](https://img.shields.io/badge/status-in%20development-E08A00)

MachineGuard measures the vibration, current, supply voltage and temperature of a small DC motor. It warns the
operator when a value is too high, and it stops the motor when a value is critical or when a sensor is lost.

The Cortex-M4 reads the sensors. The Cortex-M7 makes the decisions and controls the motor.

## Contents

- [Features](#features)
- [System architecture](#system-architecture)
- [State machine](#state-machine)
- [FreeRTOS design](#freertos-design)
- [Hardware and wiring](#hardware-and-wiring)
- [Build and flash](#build-and-flash)
- [How to use it](#how-to-use-it)
- [Protection limits](#protection-limits)
- [Measurements](#measurements)
- [Project structure](#project-structure)
- [Status](#status)
- [Third-party libraries](#third-party-libraries)
- [Team](#team)

## Features

- **Two levels of protection:** a warning while the motor keeps running, and a fault that stops the motor.
- **Latched fault:** the motor cannot start again until the problem is gone and the operator resets the system.
- **Learned vibration limits:** the system measures the normal vibration for each motor power, and calculates the
  limits from it.
- **Checks itself:** it detects a lost sensor, a disconnected motor, and missing data from the Cortex-M4.
- **Clear feedback:** OLED display, three LEDs, buzzer sounds, and a serial log with the reason for every fault.

## System architecture

```mermaid
flowchart LR
  subgraph IN["Sensors and inputs"]
    MPU["MPU6500<br/>vibration"]
    INA["INA219<br/>current and voltage"]
    LM["LM35<br/>temperature"]
    JOY["Joystick"]
    BTN["Button"]
  end
  subgraph M4["Cortex-M4: measure"]
    T1["MPU6050Task"]
    T2["INA219Task"]
    T3["TemperatureTask"]
    T4["JoystickTask"]
    PUB["PublishTask"]
  end
  SH[("Shared memory<br/>SRAM4")]
  subgraph M7["Cortex-M7: decide and control"]
    MON["MonitorTask<br/>state machine"]
    DIS["SensorTask<br/>display"]
    LOG["LogTask"]
  end
  subgraph OUT["Outputs"]
    MOT["L9110S driver<br/>and motor"]
    LED["LEDs and buzzer"]
    OLED["OLED"]
    PC["Serial log"]
  end
  MPU --> T1
  INA --> T2
  LM --> T3
  JOY --> T4
  T1 --> PUB
  T2 --> PUB
  T3 --> PUB
  T4 --> PUB
  PUB --> SH
  SH --> MON
  BTN -->|"interrupt and queue"| MON
  MON --> MOT
  MON --> LED
  MON -->|"queue"| DIS
  MON -->|"queue"| LOG
  DIS --> OLED
  LOG --> PC
  %% Empty space, so that the zoom buttons of GitHub do not cover the outputs
  OLED ~~~ SPACE["empty space here"]
  style SPACE fill:none,stroke:none,color:transparent
```

## State machine

```mermaid
stateDiagram-v2
  state "RUN NORMAL" as NORMAL
  state "RUN WARNING" as WARNING
  state "FAULT LATCHED" as FAULT
  [*] --> STOPPED
  STOPPED --> NORMAL: T1 start
  NORMAL --> WARNING: T3 value above the warning limit
  WARNING --> NORMAL: T4 normal again for 2 s
  NORMAL --> STOPPED: T5 stop
  WARNING --> STOPPED: T5 stop
  NORMAL --> FAULT: T6 critical value or lost sensor
  WARNING --> FAULT: T6 critical value or lost sensor
  FAULT --> STOPPED: T7 reset
```

| Rule | Behaviour |
|---|---|
| Start refused (T2) | A value is above its limit, or a sensor does not work |
| Reset refused (T8) | The problem is still there, or the motor has been off for less than 2 s |
| Priority | Fault first, then stop, then warning |

## FreeRTOS design

| Core | Task | Priority | Runs every | Job, and why it has this priority |
|---|---|---|---|---|
| M7 | `MonitorTask` | Above normal | 20 ms, or at once for a button | State machine, motor, LEDs and buzzer. Highest on this core, because it protects the motor. |
| M7 | `SensorTask` | Normal | 100 ms | OLED display. A late picture is not dangerous. The name comes from an early version. |
| M7 | `LogTask` | Low | 1 s, or at once for an event | Serial log. It must never delay the protection. |
| M7 | `defaultTask` | Normal | – | Created by STM32CubeMX, does no work. |
| M4 | `MPU6050Task` | Normal | 10 ms | Vibration. Highest on this core, because it has the shortest period. |
| M4 | `INA219Task` | Below normal | 100 ms | Current and supply voltage. |
| M4 | `TemperatureTask` | Low | 500 ms | Temperature changes slowly. |
| M4 | `JoystickTask` | Low | 20 ms | Joystick position and press. |
| M4 | `PublishTask` | Low | 100 ms | Sends one complete set of values to the Cortex-M7. |

**Communication**

| From → to | Method |
|---|---|
| Button interrupt → `MonitorTask` | Queue, 8 events |
| `MonitorTask` → `SensorTask` | Queue with one place, always the newest values |
| `MonitorTask` → `LogTask` | Queue, 8 events. It never waits when the queue is full. |
| Cortex-M4 → Cortex-M7 | Shared memory at `0x38000000`. A counter shows when the data is being written, so the Cortex-M7 never uses half-written values. |

## Hardware and wiring

> **Warning:** turn off all power before you change a wire. The motor supply, the driver and the board must have
> a common GND. Never connect the motor supply to the 3V3 pin of the board.

| Part | Part pin | Board pin | Interface |
|---|---|---|---|
| OLED 1.3", 128 × 64, SH1106 | SCK / SDA | PB8 (D15) / PB9 (D14) | I2C1 |
| MPU6500 | SCL / SDA | PF14 / PF15 | I2C4 |
| INA219 | SCL / SDA | PB10 / PB11 | I2C2 |
| LM35 | OUT, through a 10 kΩ resistor | PA3 (A0) | ADC1 |
| Joystick KY-023 | VRy / VRx / SW | PC0 (A1) / PC3_C (A2) / PB1 (A3) | ADC3, GPIO |
| L9110S motor driver | A-1A / A-1B | PF9 / PF7 | TIM14 PWM at 20 kHz, GPIO |
| Start / stop / reset button | One side, the other side to GND | PF8 | Interrupt |
| LEDs: green / yellow / red | One resistor for each LED, to GND | PG14 (D2) / PE13 (D3) / PD14 (D10) | GPIO |
| Passive buzzer | Both legs. Recommended: 330 Ω in series, never less than 150 Ω | PB5 (D11) and PA5 (D13) | TIM3, TIM2 |

**Power**

| Part | Supply |
|---|---|
| OLED, MPU6500, INA219 | 3.3 V |
| Joystick, pin marked "+5V" | **3.3 V, never 5 V** |
| LM35 | 5 V |
| Motor | Separate 5 V supply → INA219 `VIN+` → INA219 `VIN-` → L9110S `VCC` |

## Build and flash

**You need:** a NUCLEO-H755ZI-Q board, a USB cable, and STM32CubeIDE 2.3.0. The project was created with
STM32CubeMX 6.19.0 and STM32CubeH7 1.13.0. All required libraries are in this repository.

1. Clone the repository:
   ```bash
   git clone https://github.com/RoyEid/MachineGuard.git
   ```
2. In STM32CubeIDE, open **File → Import → General → Existing Projects into Workspace**.
3. Choose the cloned folder, turn on **Search for nested projects**, and select `MachineGuard_CM4` and
   `MachineGuard_CM7`.
4. Build `MachineGuard_CM4` first, then `MachineGuard_CM7`.
5. Connect the ST-LINK USB port of the board.
6. Create a debug configuration for `MachineGuard_CM7`. In its **Startup** tab, add the `.elf` file of
   `MachineGuard_CM4`, so that both cores are programmed.
7. Start it, then press the black RESET button.

**Serial log:** open the ST-LINK virtual COM port at 115200 baud, 8 data bits, no parity, 1 stop bit.
Every change of state is one line, in this format:

```text
[12.345 s] T6: RUN_NORMAL -> FAULT_LATCHED (MPU LOST)
```

## How to use it

| Control | Action |
|---|---|
| Button | Start, stop, or reset after a fault |
| Joystick up / down | Motor power, 50 to 100 % in steps of 10 % |
| Joystick left / right | Next or previous page on the OLED |
| Joystick press | Once: silence the alarm. Twice: back to 70 % |

| LED | Meaning |
|---|---|
| Green | Motor runs, all values normal |
| Yellow | Warning, the motor still runs |
| Red | Fault, the motor is off |

The displayed 50 to 100 % is a real PWM duty of 70 to 100 %, because our motor is too weak below that.

## Protection limits

> These are **test values**. The final limits will come from measurements on the real motor.
> They are all at the top of `CM7/Core/Src/main.c`.

| Problem | Warning | Fault: the motor stops |
|---|---|---|
| Vibration | Normal value × 1.7 + 0.03 g | Normal value × 3 + 0.10 g, and always above 1.5 g |
| Current | 400 mA | 700 mA (the driver allows 800 mA) |
| Motor disconnected | – | Less than 20 mA for 1 s |
| Supply voltage | Below 4.7 V or above 5.5 V | Below 4.3 V or above 5.8 V |
| Temperature | 45 °C | 60 °C |
| Sensor or Cortex-M4 lost | – | Yes |

## Measurements

**Motor current**, measured with the INA219 on our prototype:

| PWM duty | 50 % | 60 % | 70 % | 80 % | 90 % | 100 % |
|---|---|---|---|---|---|---|
| Current | 57 mA | 80 mA | 115 mA | 150 mA | 170 mA | 200 mA |

**Memory**, STM32CubeIDE Debug build:

| Core | Flash | RAM |
|---|---|---|
| Cortex-M7 | 66.3 KB of 1024 KB (6.5 %) | 23.7 KB of 512 KB (4.6 %) |
| Cortex-M4 | 33.3 KB of 1024 KB (3.3 %) | 20.9 KB of 288 KB (7.2 %) |

The serial log also shows the smallest free stack of every task.

## Project structure

```text
MachineGuard/
├── CM4/                 Cortex-M4 project: sensors and joystick
│   └── Core/Src/main.c
├── CM7/                 Cortex-M7 project: state machine, motor, display, log
│   └── Core/Src/main.c
├── Common/              Start-up code for both cores
├── Drivers/             CMSIS, STM32 HAL and board support files
├── Middlewares/         FreeRTOS
└── MachineGuard.ioc     STM32CubeMX configuration
```

## Status

The project is in development. Still to do:

- [ ] Test every fault on the real board
- [ ] Set the final limits from measurements
- [ ] Replace the joystick module: left / right and press do not work on our prototype
- [ ] Add a watchdog
- [ ] Record the final stack measurements

## Third-party libraries

| Library | Version | Folder |
|---|---|---|
| FreeRTOS kernel, with the CMSIS-RTOS2 layer | 10.6.2 | `Middlewares/Third_Party/FreeRTOS` |
| STM32H7xx HAL driver (STMicroelectronics) | 1.11.6 | `Drivers/STM32H7xx_HAL_Driver` |
| STM32H7xx Nucleo board support (STMicroelectronics) | from STM32CubeH7 1.13.0 | `Drivers/BSP` |
| CMSIS (Arm and STMicroelectronics) | from STM32CubeH7 1.13.0 | `Drivers/CMSIS` |

Each library keeps its own license.

## Team

Roy Eid ([@RoyEid](https://github.com/RoyEid)), Shatha Awarkeh and Charbel Makhoul

CENG507 – Embedded System Design, Lebanese International University, Fall 2026–2027
