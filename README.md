<a id="readme-top"></a>

<p align="center">
  <img src="docs/banner.svg" width="100%" alt="MachineGuard. An oscilloscope screen: the vibration of a motor grows, passes the warning limit and then the fault limit. The motor PWM stops, and the state changes to fault latched.">
</p>

<h1 align="center">MachineGuard</h1>

<p align="center">
  <b>Real-time monitoring and protection of a DC motor on a dual-core STM32H755, with FreeRTOS on both cores.</b>
</p>

<p align="center">
  <img alt="STM32H755ZI" src="https://img.shields.io/badge/MCU-STM32H755ZI-16808F?style=flat-square&labelColor=06141D&logo=stmicroelectronics&logoColor=white">
  <img alt="FreeRTOS 10.6.2 on both cores" src="https://img.shields.io/badge/FreeRTOS-10.6.2_on_both_cores-16808F?style=flat-square&labelColor=06141D">
  <img alt="C" src="https://img.shields.io/badge/Language-C-16808F?style=flat-square&labelColor=06141D&logo=c&logoColor=white">
  <img alt="STM32CubeIDE 2.3.0" src="https://img.shields.io/badge/STM32CubeIDE-2.3.0-16808F?style=flat-square&labelColor=06141D">
  <img alt="Status: in development" src="https://img.shields.io/badge/Status-in_development-E08A00?style=flat-square&labelColor=06141D">
</p>

<p align="center">
  <a href="#overview">Overview</a> &nbsp;•&nbsp;
  <a href="#system-architecture">Architecture</a> &nbsp;•&nbsp;
  <a href="#state-machine">State machine</a> &nbsp;•&nbsp;
  <a href="#freertos-design">FreeRTOS</a> &nbsp;•&nbsp;
  <a href="#hardware-and-wiring">Wiring</a> &nbsp;•&nbsp;
  <a href="#build-and-flash">Build and flash</a> &nbsp;•&nbsp;
  <a href="#status">Status</a>
</p>

| At a glance | |
|:--|:--|
| **What it does** | Measures vibration, current, supply voltage and temperature of a small DC motor. Warns the operator, and stops the motor when a value is critical or a sensor is lost. |
| **Problem it solves** | A motor often shows small signs before it fails: more vibration, more current, more heat. Nobody watches it all day. |
| **Built with** | NUCLEO-H755ZI-Q, FreeRTOS, C, MPU6500, INA219, LM35, L9110S, OLED |
| **Skills shown** | Real-time firmware, two cores with shared memory, sensor drivers, state machines, fault handling |
| **Most interesting part** | The Cortex-M4 measures and the Cortex-M7 decides. They share one block of memory [without half-written values](#engineering-challenges). |
| **Run it** | [Wire it](#hardware-and-wiring), then [build and flash](#build-and-flash) |

<p align="center">
  <img src="docs/machineguard-prototype.jpg" width="100%" alt="The MachineGuard prototype: the NUCLEO board between two breadboards with the motor, the sensors, the joystick, the OLED, the LEDs and the buzzer">
  <br><em>Our prototype</em>
</p>

---

## Overview

**The problem.** A motor that vibrates too much, takes too much current or gets too hot can damage itself and the machine
around it. The same is true when a sensor cable breaks: the system looks healthy, but nobody measures any more.

**The solution.** MachineGuard measures the motor all the time and compares the values with two limits. Above the first limit
it warns, and the motor keeps running. Above the second limit, or when a sensor is lost, it stops the motor and keeps it
stopped until the operator has solved the problem and pressed the button.

### Features

- **Two levels of protection:** a warning while the motor keeps running, and a fault that stops the motor.
- **Latched fault:** the motor cannot start again until the problem is gone and the operator resets the system.
- **Learned vibration limits:** the system measures the normal vibration for each motor power, and calculates the
  limits from it.
- **Checks itself:** it detects a lost sensor, a disconnected motor, and missing data from the Cortex-M4.
- **Clear feedback:** OLED display, three LEDs, buzzer sounds, and a serial log with the reason for every fault.

## Skills and technologies

| Area | Used in this project |
|---|---|
| Embedded C | STM32 HAL, direct register programming (ADC and timers), interrupts |
| Real-time systems | FreeRTOS tasks, priorities, queues, critical sections, stack measurement |
| Dual-core programming | Cortex-M7 and Cortex-M4, shared memory, memory barriers, hardware semaphore at start-up |
| Interfaces | I2C, UART, ADC, PWM, GPIO, external interrupts |
| Sensors and control | Vibration, current, voltage and temperature measurement, DC motor control |
| Software design | State machine, fault handling, separate warning and release limits, debouncing, recovery of a lost sensor |
| Hardware | Breadboard wiring, soldering, tests with a multimeter |
| Tools | STM32CubeIDE, STM32CubeMX, ST-LINK debugger, Git and GitHub |

## System architecture

<p align="center">
  <img src="docs/architecture.svg" width="100%" alt="Architecture: the sensors, the joystick and the button are the inputs. Four Cortex-M4 tasks read the sensors and the joystick, and PublishTask writes the values to shared memory. On the Cortex-M7, MonitorTask runs the state machine and controls the motor driver, the LEDs and the buzzer. SensorTask draws the OLED and LogTask writes the serial log.">
</p>

## State machine

```mermaid
%%{init: {"theme":"base","themeVariables":{"primaryColor":"#5BE3F0","primaryTextColor":"#06141D","primaryBorderColor":"#0E6F7E","lineColor":"#6E7781","textColor":"#06141D","clusterBkg":"#E3F9FB","clusterBorder":"#16808F","titleColor":"#06141D","edgeLabelBackground":"#E3F9FB","tertiaryColor":"#E3F9FB","tertiaryTextColor":"#06141D","actorBkg":"#5BE3F0","actorBorder":"#0E6F7E","actorTextColor":"#06141D","actorLineColor":"#6E7781","signalColor":"#6E7781","signalTextColor":"#6E7781","noteBkgColor":"#E3F9FB","noteTextColor":"#06141D","noteBorderColor":"#16808F","attributeBackgroundColorOdd":"#FFFFFF","attributeBackgroundColorEven":"#E3F9FB","transitionColor":"#6E7781","transitionLabelColor":"#06141D","stateLabelColor":"#06141D","labelBoxBkgColor":"#E3F9FB","labelBoxBorderColor":"#16808F","labelTextColor":"#06141D","loopTextColor":"#6E7781","activationBkgColor":"#E3F9FB","activationBorderColor":"#16808F","secondaryColor":"#E3F9FB","secondaryBorderColor":"#16808F","tertiaryBorderColor":"#16808F","rowOdd":"#FFFFFF","rowEven":"#E3F9FB","useGradient":false,"gradientStart":"#0E6F7E","gradientStop":"#0E6F7E"}}}%%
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
| Passive buzzer | One leg, the other leg to GND. For a louder sound, connect the other leg to PA5 (D13). Recommended: 330 Ω in series, never less than 150 Ω | PB5 (D11) | TIM3, TIM2 |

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

## Engineering challenges

| Challenge | How it is solved |
|:--|:--|
| Two cores use the same memory, and one can read while the other writes | A counter in the shared block shows when the Cortex-M4 is writing. The Cortex-M7 reads again when the counter changed. Memory barriers keep the order of the accesses. |
| The protection must not wait for slow work | The OLED and the serial log have their own tasks with a lower priority. `MonitorTask` puts values in a queue and never waits when it is full. |
| Vibration depends on the motor power | The normal value is learned for each power step, and the limits are calculated from it. |
| A value close to the limit must not switch on and off | The warning ends below a lower limit, and only after 2 s of normal values. |
| A sensor cable gets loose | The Cortex-M4 notices the lost sensor and starts it again. The Cortex-M7 also stops the motor when the Cortex-M4 itself is silent. |

## Measurements

**Motor current**, measured with the INA219 on our prototype:

| PWM duty | 50 % | 60 % | 70 % | 80 % | 90 % | 100 % |
|---|---|---|---|---|---|---|
| Current | 57 mA | 80 mA | 115 mA | 150 mA | 170 mA | 200 mA |

**Memory**, STM32CubeIDE Debug build:

| Core | Flash | RAM |
|---|---|---|
| Cortex-M7 | 66.3 KB of 1024 KB (6.5 %) | 23.7 KB of 512 KB (4.6 %) |
| Cortex-M4 | 33.8 KB of 1024 KB (3.3 %) | 20.9 KB of 288 KB (7.2 %) |

The serial log also shows the smallest free stack of every task. Measured on the board on 31 December 2026:

| Core | Task | Stack | Smallest free |
|---|---|---:|---:|
| M7 | `MonitorTask` | 1536 B | 988 B |
| M7 | `SensorTask` | 1536 B | 600 B |
| M7 | `LogTask` | 2048 B | 908 B |
| M7 | `defaultTask` | 512 B | 384 B |
| M4 | `MPU6050Task` | 2048 B | 1700 B |
| M4 | `INA219Task` | 1024 B | 624 B |
| M4 | `PublishTask` | 1024 B | 820 B |
| M4 | `TemperatureTask` | 1024 B | 624 B |
| M4 | `JoystickTask` | 1024 B | 704 B |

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
├── docs/                Pictures for this README
└── MachineGuard.ioc     STM32CubeMX configuration
```

## Status

The project is in development.

- [x] Test start, stop, lost vibration sensor and reset on the real board
- [ ] Test the other warnings and faults on the real board
- [ ] Set the final limits from measurements
- [ ] Replace the joystick module: left / right and press do not work on our prototype
- [ ] Add a watchdog

## Third-party libraries

| Library | Version | Folder |
|---|---|---|
| FreeRTOS kernel, with the CMSIS-RTOS2 layer | 10.6.2 | `Middlewares/Third_Party/FreeRTOS` |
| STM32H7xx HAL driver (STMicroelectronics) | 1.11.6 | `Drivers/STM32H7xx_HAL_Driver` |
| STM32H7xx Nucleo board support (STMicroelectronics) | from STM32CubeH7 1.13.0 | `Drivers/BSP` |
| CMSIS (Arm and STMicroelectronics) | from STM32CubeH7 1.13.0 | `Drivers/CMSIS` |

Each library keeps its own license.

## Team

**Roy Eid** ([@RoyEid](https://github.com/RoyEid)), **Shatha Awarkeh** and **Charbel Makhoul**

CENG507 – Embedded System Design, Lebanese International University, Fall 2026–2027

<p align="center">
  <img src="docs/footer.svg" width="100%" alt="Roy Eid, Shatha Awarkeh, Charbel Makhoul. CENG507, Lebanese International University.">
</p>

<p align="right"><a href="#readme-top">Back to top</a></p>
