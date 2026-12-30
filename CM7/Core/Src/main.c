/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "queue.h"
#include "task.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/*
 * Data shared between the two cores.
 * IMPORTANT: this block must be identical in the CM4 and the CM7 main.c.
 * It is placed in SRAM4 (0x38000000), a memory that both cores can access.
 * Cortex-M4 writes it, Cortex-M7 only reads it.
 */
typedef struct
{
    uint32_t layoutId;        /* SHARED_LAYOUT_ID once CM4 has written data */
    uint32_t number;          /* snapshot number, +1 every 100 ms */
    uint32_t mpuValid;        /* 1 = vibration sensor is delivering data */
    uint32_t vibrationValid;  /* 1 = vibration_g can be used */
    uint32_t inaValid;        /* 1 = busVoltage_V and current_mA can be used */
    float    vibration_g;
    float    busVoltage_V;
    float    current_mA;
    uint32_t mpuErrors;       /* times the sensor was lost */
    uint32_t inaErrors;
    uint32_t mpuGlitches;     /* single failed readings */
    uint32_t mpuPowerLosses;
    uint32_t mpuBusStuck;
    uint32_t inaGlitches;
    uint32_t stackFreeMpu;    /* smallest free stack of the CM4 tasks, bytes */
    uint32_t stackFreeIna;
    uint32_t stackFreePublish;
    uint32_t tempValid;       /* 1 = temperature_C can be used */
    float    temperature_C;
    uint32_t tempProblem;     /* TEMP_xxx number below */
    uint32_t tempErrors;      /* times the sensor was lost */
    uint32_t stackFreeTemp;
    uint32_t joyValid;        /* 1 = the joystick is connected */
    int32_t  joyPosition;     /* -1000 ... +1000 = -100.0 % ... +100.0 % */
    uint32_t joyPresses;      /* how often the stick was pressed */
    uint32_t stackFreeJoy;
    uint32_t joyProblem;      /* JOY_xxx number below */
    uint32_t joyMillivolts;   /* voltage on A1 */
    uint32_t joySwitch;       /* 1 = the stick is pressed now */
    uint32_t joyReference_mV; /* converter test: must be about 1210 */
    uint32_t joyXProblem;     /* the same for left / right (VRx on A2) */
    int32_t  joyXPosition;
    uint32_t joyXMillivolts;
} SensorSnapshot_t;
/* Values of tempProblem */
#define TEMP_OK               0U
#define TEMP_NOT_CONNECTED    1U      /* nothing on pin A0 */
#define TEMP_NO_SIGNAL        2U      /* A0 is at 0 V: LM35 has no power */
#define TEMP_TOO_HIGH         3U      /* more than 1.1 V: wiring problem */
#define TEMP_ADC_ERROR        4U      /* the converter does not answer */
typedef struct
{
    volatile uint32_t sequence;   /* odd while CM4 is writing */
    volatile SensorSnapshot_t data;
} SharedArea_t;
/* Joystick: what is wrong (the same numbers on both cores) */
#define JOY_OK                0U
#define JOY_NOT_CONNECTED     1U      /* no signal on the pin */
#define JOY_TOO_LOW           2U      /* the pin stays near 0 V */
#define JOY_TOO_HIGH          3U      /* the pin stays near 3.3 V */
#define JOY_ADC_ERROR         4U      /* the converter does not answer */
#define JOY_MEASURING_MIDDLE  5U      /* do not touch the stick for 0.5 s */
#define SHARED_ADDRESS        0x38000000UL
#define SHARED_AREA           ((SharedArea_t *)SHARED_ADDRESS)
#define SHARED_LAYOUT_ID      0x4D470008UL
_Static_assert(sizeof(SharedArea_t) == 136U, "Shared data layout changed");
/* The four states of the supervisory state machine (report, Section 7) */
typedef enum
{
    STATE_STOPPED = 0,            /* motor off, waiting for START */
    STATE_RUN_NORMAL,             /* motor on, everything normal */
    STATE_RUN_WARNING,            /* motor on, noncritical problem */
    STATE_FAULT_LATCHED           /* motor off until RESET */
} SystemState_t;
/* Reason for a warning, a fault or a refused command */
typedef enum
{
    CAUSE_NONE = 0,
    CAUSE_M4_LOST,                /* no data from Cortex-M4 */
    CAUSE_MPU_LOST,               /* no valid vibration data */
    CAUSE_INA_LOST,               /* no valid voltage/current data */
    CAUSE_VIBRATION,
    CAUSE_CURRENT,
    CAUSE_TEMP_LOST,              /* no valid temperature */
    CAUSE_TEMPERATURE,
    CAUSE_VOLTAGE,                /* the 5 V supply is too low or too high */
    CAUSE_MOTOR_OPEN              /* motor on, but almost no current */
} Cause_t;
/* Events and guards for one step of the state machine (1 = true) */
typedef struct
{
    uint8_t fault;                /* critical condition or missing data */
    uint8_t stop;
    uint8_t warn;
    uint8_t recover;
    uint8_t start;
    uint8_t reset;
    uint8_t ready;                /* READY: all data valid and normal */
    uint8_t clear;                /* CLEAR: no critical condition */
    uint8_t atRest;               /* AT_REST: the shaft has stopped */
} FsmInput_t;
/* Transition numbers of Table 5 in the report */
typedef enum
{
    T_NONE = 0, T1_START = 1, T2_START_REFUSED, T3_WARN, T4_RECOVER,
    T5_STOP, T6_FAULT, T7_RESET, T8_RESET_REFUSED
} Transition_t;
/* Message from MonitorTask to LogTask: one transition of the state machine */
typedef struct
{
    uint32_t time_ms;
    Transition_t transition;
    SystemState_t from;
    SystemState_t to;
    Cause_t cause;
} LogEvent_t;
/* Message from MonitorTask to the display (Cortex-M7 only) */
typedef struct
{
    SensorSnapshot_t data;
    SystemState_t state;
    uint32_t page;                /* 0 = values, 1 = limits, 2 = events */
    uint32_t power;               /* chosen motor power in % */
    Cause_t cause;                /* reason of the warning or the fault */
    const char *line1;            /* two text lines, 10 characters each */
    const char *line2;
} DisplayStatus_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* DUAL_CORE_BOOT_SYNC_SEQUENCE: Define for dual core boot synchronization    */
/*                             demonstration code based on hardware semaphore */
/* This define is present in both CM7/CM4 projects                            */
/* To comment when developping/debugging on a single core                     */
#define DUAL_CORE_BOOT_SYNC_SEQUENCE
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
#ifndef HSEM_ID_0
#define HSEM_ID_0 (0U) /* HW semaphore 0*/
#endif
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* MonitorTask runs at least every 20 ms, and at once after a button press */
#define MONITOR_PERIOD_MS     20U
/* No new snapshot for this time = connection to Cortex-M4 lost */
#define LINK_TIMEOUT_MS       500U
/* OLED: the animation moves every 100 ms, the numbers change every 500 ms
 * (faster numbers would be difficult to read) */
#define DISPLAY_FRAME_MS      100U
#define DISPLAY_NUMBERS_MS    500U
/* The motor makes electrical noise, which can change the picture, the settings
 * or even switch the OLED off. So nothing is sent only once:
 *   every frame:   two of the 8 parts of the picture are sent again
 *   every 500 ms:  the settings and "screen on" are sent again
 *   every frame:   the OLED is asked if it is still on
 * The OLED is never switched off by the program after the loading screen, so
 * nothing here can make it blink. */
#define DISPLAY_SETTINGS_MS   500U
#define DISPLAY_PAUSE_MS      500U    /* motor starts: send nothing, too noisy */
#define DISPLAY_MAX_FAILS     10U     /* so many bad frames = connect again */
/* Loading screen: every check is visible at least MIN and waits at most MAX */
#define BOOT_ITEMS            4U
#define BOOT_ITEM_MIN_MS      300U
#define BOOT_ITEM_MAX_MS      4000U
#define BOOT_FRAME_MS         50U
/*
 * Vibration limits. The normal vibration depends on the motor and on how the
 * MPU is fixed, so the program measures it: at the first start after power-on
 * it waits until the speed is stable, then it takes the average of the next
 * seconds. This is "normal", and the limits are calculated from it:
 *   warning  = normal x 1.7 + 0.03 g
 *   release  = normal x 1.35 + 0.02 g
 *   critical = normal x 3.0 + 0.10 g
 * The three values below are the lowest limits, for a very quiet motor.
 * Above VIBRATION_MAX_G it is always a fault, also while learning.
 */
#define VIBRATION_WARN_G      0.050f
#define VIBRATION_RELEASE_G   0.030f
#define VIBRATION_CRITICAL_G  0.500f
#define VIBRATION_MAX_G       1.500f
/* Speeding up shakes more. The vibration value is also up to 2 s old (it is
 * the average of 1 s and changes once per second). So wait this long: */
#define LEARN_WAIT_MS         4000U
#define LEARN_TIME_MS         6000U   /* then measure "normal" for 6 s */
/* The current limits are still test values */
/* The L9110S motor driver allows 800 mA, so stop before that */
#define CURRENT_WARN_MA       400.0f
#define CURRENT_RELEASE_MA    300.0f
#define CURRENT_CRITICAL_MA   700.0f
/*
 * Motor disconnected: the motor is on, but takes almost no current.
 * Measured on our board: 4 to 5 mA when the motor is off, 57 mA or more when
 * it turns. So less than 20 mA for 1 s means a cut wire or a broken driver.
 */
#define MOTOR_OPEN_MA         20.0f
#define MOTOR_OPEN_MS         1000U
/*
 * Supply voltage of the motor. Measured: 5.17 to 5.21 V with the motor off.
 * The limits are test values. A short dip is ignored: the voltage must be
 * wrong for 300 ms before it is a fault.
 */
#define VOLTAGE_NOMINAL_V        5.0f
#define VOLTAGE_WARN_LOW_V       4.70f
#define VOLTAGE_RELEASE_LOW_V    4.80f
#define VOLTAGE_CRITICAL_LOW_V   4.30f
#define VOLTAGE_WARN_HIGH_V      5.50f
#define VOLTAGE_RELEASE_HIGH_V   5.40f
#define VOLTAGE_CRITICAL_HIGH_V  5.80f
#define VOLTAGE_CONFIRM_MS       300U
/* Temperature of the motor. Room temperature is about 20 C. The limits are
 * test values: measure the motor when it is warm, then choose the final ones.
 * To test the warning with a warm finger, write 28 and 26 for a moment. */
#define TEMPERATURE_WARN_C     45.0f
#define TEMPERATURE_RELEASE_C  40.0f
#define TEMPERATURE_CRITICAL_C 60.0f
/* A motor gets hot slowly, so a jump of one value is only electrical noise */
#define TEMPERATURE_CONFIRM_MS 1500U
/*
 * 1 = the temperature protects the motor: too hot or no signal = fault.
 * 0 = it is only shown, it cannot stop the motor (use it without the LM35).
 */
#define TEMPERATURE_INSTALLED 1
/* The vibration value is already the average of 1 second and changes once per
 * second, so one value above the limit is enough for a warning. */
#define WARN_CONFIRM_MS       500U    /* must last this long to warn */
#define RECOVER_HOLD_MS       2000U   /* must be normal this long to recover */
/*
 * No sensor measures the rotation, so assume that the shaft stops within
 * this time.
 */
#define MOTOR_COAST_MS        2000U
/*
 * Motor driver L9110S, channel A:
 *   PF9 (CN9 pin 28, TIM14 channel 1) ---> A-1A   PWM: how strong it turns
 *   PF7 (CN9 pin 26)                  ---> A-1B   always low (one direction)
 * Both low = motor off.
 * A stopped motor needs more power to begin turning than to keep turning.
 * So the motor first gets a short full-power push, then the running power.
 */
#define MOTOR_PWM_PERIOD      3200U   /* 64 MHz / 3200 = 20 kHz */
#define MOTOR_PUSH_PERCENT    100U    /* start push: full power... */
#define MOTOR_PUSH_MS         400U    /* ...for this short time only */
/* The power goes up step by step, not suddenly. A sudden start takes a very
 * high current for a moment and disturbs the OLED and the sensors. */
#define MOTOR_RAMP_MS         200U
#define MOTOR_RAMP_FROM       30U     /* percent */
/*
 * Joystick:
 *   up / down    = motor power +10 % / -10 % (one push = one step)
 *   left / right = other page on the OLED, it never changes the motor
 *   press once   = the alarm is quiet, press twice = back to 70 %
 * START, STOP and RESET are only on the button, so nobody can start the motor
 * by touching the stick. The power can change in STOP and RUN. During a
 * warning (current or temperature) it can only go down.
 * Below 50 % the motor may stay still although the power is on.
 */
#define MOTOR_MIN_PERCENT     50U
/*
 * Our motor almost stops with a real power of 50 %. So 50 % on the OLED gives
 * the real power below, and 100 % on the OLED is still 100 %:
 *   OLED: 50  60  70  80  90  100 %
 *   real: 70  76  82  88  94  100 %   ("pwm=" in the serial log)
 * Still too slow at 50 %: write a bigger number here (never more than 100).
 */
#define MOTOR_REAL_MIN        70U
#define MOTOR_STEP_PERCENT    10U
#define MOTOR_LEVELS          6U      /* 50, 60, 70, 80, 90, 100 % */
#define MOTOR_FIRST_LEVEL     2U      /* power-on: 70 % */
#define VIB_GROUP             1U      /* every level has its own limits */
#define VIB_GROUPS            (((MOTOR_LEVELS - 1U) / VIB_GROUP) + 1U)
#define JOY_REVERSED          0       /* up and down are swapped: write 1 */
#define JOY_X_REVERSED        0       /* left and right are swapped: write 1 */
#define JOY_PUSHED            60      /* pushed more than 60 of 100 = one step */
#define JOY_RELEASED          30      /* less than 30 of 100 = let go */
#define JOY_REPEAT_MS         700U    /* hold up or down: next step */
#define JOY_DOUBLE_MS         600U    /* two presses in this time = double */
#define DISPLAY_PAGES         3U
/* The board shows the joystick without a PC:
 *   green LED blinks fast   = you move or press the stick, it works
 *   yellow LED blinks slowly (motor stopped) = a joystick wire is wrong,
 *                             the OLED says which one */
#define JOY_TEXT_MS           1000U
#define JOY_BAD_MS            1500U   /* a problem must last this long */
#define JOY_LOG               1       /* 1 = one joystick line every second */
#define JOY_MESSAGE_MS        2000U   /* show the new power for 2 s */
/*
 * A motor that was blocked during a warning may stay still when it is free
 * again. So it gets the same push again: when the warning ends, and also
 * during a "too much current" warning (blocked motor), a few times only.
 */
#define MOTOR_REPUSH_MS       3000U   /* time between two pushes */
#define MOTOR_REPUSH_MAX      3U      /* pushes during one warning */
/*
 * Every motor takes a high current for a moment when it starts. The current
 * limit is ignored during this time only. It must be longer than the push,
 * because the current is measured every 100 ms.
 */
#define MOTOR_START_MS        800U
/* LED test at power-on: green blinks 1 time, yellow 2 times, red 3 times.
 * The number of blinks shows which pin an LED is really connected to. */
#define LAMP_BLINK_MS         700U    /* one blink: on + off */
#define LAMP_ON_MS            400U    /* the "on" part of one blink */
/*
 * Buzzer between D11 (PB5, timer 3 channel 2) and D13 (PA5, timer 2 channel 1),
 * with a resistor of 330 ohm, or 150 ohm for a louder sound. Never less than
 * 150 ohm: a pin of the STM32 may give 20 mA at most.
 * When D11 is 1, D13 is 0, and the other way round. So the buzzer gets +3.3 V
 * and -3.3 V, which is two times more than between D11 and GND. With the
 * second leg on GND it still works, but not so loud.
 * Every event has its own small sound, see the notes in the SOUND_... tables.
 */
#define BUZZER_QUIET_LEVEL    0       /* module that beeps ALL the time: write 1 */
#define BUZZER_ACTIVE         0       /* notes sound ugly or all the same: write 1 */
#define BUZZER_FAST_MS        4000U   /* fault: siren for 4 s, then every 3 s */
#define BUTTON_DEBOUNCE_MS    30U
#define REFUSED_MESSAGE_MS    2000U
/* Serial log: 115200 baud, through the USB cable (ST-LINK virtual COM port) */
#define LOG_STATUS_MS         1000U
#define LOG_REPORT_EVERY      10U     /* stack report every 10 status lines */
#define LOG_QUEUE_LENGTH      8U
/* Event sent by the button interrupt to MonitorTask */
#define EVENT_BUTTON          1U      /* blue button of the board */
#define EVENT_BUTTON2         2U      /* our button on the breadboard */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;

I2C_HandleTypeDef hi2c1;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for SensorTask */
osThreadId_t SensorTaskHandle;
const osThreadAttr_t SensorTask_attributes = {
  .name = "SensorTask",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for MonitorTask */
osThreadId_t MonitorTaskHandle;
const osThreadAttr_t MonitorTask_attributes = {
  .name = "MonitorTask",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for SensorQueue */
osMessageQueueId_t SensorQueueHandle;
const osMessageQueueAttr_t SensorQueue_attributes = {
  .name = "SensorQueue"
};
/* USER CODE BEGIN PV */
volatile uint8_t OLED_ACK_3C = 0;
volatile uint8_t OLED_ACK_3D = 0;
/* Data received from Cortex-M4 */
volatile SensorSnapshot_t M4_Data;       /* latest complete snapshot */
volatile uint8_t Link_OK = 0;            /* 1 = new data keeps arriving */
volatile uint32_t Link_LostCount = 0;    /* times the connection was lost */
volatile uint32_t OLED_Errors = 0;       /* disturbed transfers to the OLED */
volatile uint32_t OLED_Restores = 0;     /* times the OLED had switched off */
/* State machine */
volatile SystemState_t System_State = STATE_STOPPED;
volatile Cause_t Fault_Cause = CAUSE_NONE;      /* stored when a fault latches */
volatile uint8_t Motor_Enabled = 0;             /* 1 = motor may run */
volatile uint32_t Motor_Percent = 0;            /* PWM now, 0 to 100 */
static uint32_t Motor_StartTick = 0;
volatile uint32_t Button_Presses = 0;
volatile Cause_t LastFault_Cause = CAUSE_NONE;  /* kept after RESET, for the OLED */
volatile uint32_t LastFault_Tick = 0;
volatile uint32_t Fault_Count = 0;
volatile uint32_t Warning_Count = 0;
volatile uint32_t Last_Transition = 0;          /* T number of the report */
/*
 * One-element queue from MonitorTask to SensorTask (display).
 * MonitorTask overwrites it, so the display always gets the newest data
 * and a slow display can never block MonitorTask.
 */
static QueueHandle_t DisplayQueue = NULL;
/* Transitions waiting to be printed */
static QueueHandle_t LogQueue = NULL;
/*
 * Log task: prints to the PC.
 * Lowest priority, because printing is slow and must never delay
 * the supervisor or the display.
 */
osThreadId_t LogTaskHandle;
const osThreadAttr_t LogTask_attributes = {
  .name = "LogTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
void StartDefaultTask(void *argument);
void StartSensorTask(void *argument);
void StartMonitorTask(void *argument);

/* USER CODE BEGIN PFP */
static void Shared_Clear(void);
static uint8_t Shared_Read(SensorSnapshot_t *snapshot);
void StartLogTask(void *argument);
static void Motor_InitPins(void);
static void Motor_Init(void);
static void Motor_Set(uint8_t enable);
static void Motor_Push(uint32_t now);
static void Motor_Update(uint32_t now);
static Transition_t FSM_Step(SystemState_t *state, const FsmInput_t *in);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/*
 * Shared memory, Cortex-M7 side.
 * The data cache of Cortex-M7 is not enabled in this project. If it is
 * enabled later, SRAM4 must first be made non-cacheable with the MPU.
 */
/* Fill the shared memory with zeros before Cortex-M4 starts */
static void Shared_Clear(void)
{
    volatile uint32_t *word = (volatile uint32_t *)SHARED_ADDRESS;
    for (uint32_t i = 0; i < sizeof(SharedArea_t) / 4U; i++)
        word[i] = 0U;
    __DSB();
}
/* Read one complete snapshot. Returns 1 if it is good, 0 if not. */
static uint8_t Shared_Read(SensorSnapshot_t *snapshot)
{
    for (uint8_t attempt = 0; attempt < 5U; attempt++)
    {
        uint32_t before = SHARED_AREA->sequence;
        if ((before & 1U) != 0U)
            continue;                  /* Cortex-M4 is writing now */
        __DMB();
        *snapshot = SHARED_AREA->data;
        __DMB();
        if (SHARED_AREA->sequence == before)
            return (snapshot->layoutId == SHARED_LAYOUT_ID) ? 1U : 0U;
    }
    return 0U;
}
/* MachineGuard: 1.3-inch I2C OLED test.
 * 1 = SH1106 (common 1.3-inch 128x64); 0 = SSD1306.
 * STM32 NUCLEO-H755ZI-Q: OLED SCK -> PB8, SDA -> PB9.
 */
#define OLED_IS_SH1106 1
static uint16_t oled_addr = (uint16_t)(0x3C << 1);
/* Five-column font for the characters from space (0x20) to z; { is the degree sign. */
#define FONT_FIRST            0x20
#define FONT_LAST             0x7B
static const uint8_t oled_font[FONT_LAST - FONT_FIRST + 1][5] = {
  {0x00,0x00,0x00,0x00,0x00}, /* space */
  {0x00,0x00,0x5F,0x00,0x00}, /* ! */
  {0x00,0x07,0x00,0x07,0x00}, /* " */
  {0x14,0x7F,0x14,0x7F,0x14}, /* # */
  {0x24,0x2A,0x7F,0x2A,0x12}, /* $ */
  {0x23,0x13,0x08,0x64,0x62}, /* % */
  {0x36,0x49,0x56,0x20,0x50}, /* & */
  {0x00,0x08,0x07,0x03,0x00}, /* ' */
  {0x00,0x1C,0x22,0x41,0x00}, /* ( */
  {0x00,0x41,0x22,0x1C,0x00}, /* ) */
  {0x2A,0x1C,0x7F,0x1C,0x2A}, /* * */
  {0x08,0x08,0x3E,0x08,0x08}, /* + */
  {0x00,0x80,0x70,0x30,0x00}, /* , */
  {0x08,0x08,0x08,0x08,0x08}, /* - */
  {0x00,0x00,0x60,0x60,0x00}, /* . */
  {0x20,0x10,0x08,0x04,0x02}, /* / */
  {0x3E,0x51,0x49,0x45,0x3E}, /* 0 */
  {0x00,0x42,0x7F,0x40,0x00}, /* 1 */
  {0x72,0x49,0x49,0x49,0x46}, /* 2 */
  {0x21,0x41,0x49,0x4D,0x33}, /* 3 */
  {0x18,0x14,0x12,0x7F,0x10}, /* 4 */
  {0x27,0x45,0x45,0x45,0x39}, /* 5 */
  {0x3C,0x4A,0x49,0x49,0x31}, /* 6 */
  {0x41,0x21,0x11,0x09,0x07}, /* 7 */
  {0x36,0x49,0x49,0x49,0x36}, /* 8 */
  {0x46,0x49,0x49,0x29,0x1E}, /* 9 */
  {0x00,0x00,0x14,0x00,0x00}, /* : */
  {0x00,0x40,0x34,0x00,0x00}, /* ; */
  {0x00,0x08,0x14,0x22,0x41}, /* < */
  {0x14,0x14,0x14,0x14,0x14}, /* = */
  {0x00,0x41,0x22,0x14,0x08}, /* > */
  {0x02,0x01,0x59,0x09,0x06}, /* ? */
  {0x3E,0x41,0x5D,0x59,0x4E}, /* @ */
  {0x7E,0x11,0x11,0x11,0x7E}, /* A */
  {0x7F,0x49,0x49,0x49,0x36}, /* B */
  {0x3E,0x41,0x41,0x41,0x22}, /* C */
  {0x7F,0x41,0x41,0x22,0x1C}, /* D */
  {0x7F,0x49,0x49,0x49,0x41}, /* E */
  {0x7F,0x09,0x09,0x09,0x01}, /* F */
  {0x3E,0x41,0x49,0x49,0x7A}, /* G */
  {0x7F,0x08,0x08,0x08,0x7F}, /* H */
  {0x00,0x41,0x7F,0x41,0x00}, /* I */
  {0x20,0x40,0x41,0x3F,0x01}, /* J */
  {0x7F,0x08,0x14,0x22,0x41}, /* K */
  {0x7F,0x40,0x40,0x40,0x40}, /* L */
  {0x7F,0x02,0x0C,0x02,0x7F}, /* M */
  {0x7F,0x04,0x08,0x10,0x7F}, /* N */
  {0x3E,0x41,0x41,0x41,0x3E}, /* O */
  {0x7F,0x09,0x09,0x09,0x06}, /* P */
  {0x3E,0x41,0x51,0x21,0x5E}, /* Q */
  {0x7F,0x09,0x19,0x29,0x46}, /* R */
  {0x46,0x49,0x49,0x49,0x31}, /* S */
  {0x01,0x01,0x7F,0x01,0x01}, /* T */
  {0x3F,0x40,0x40,0x40,0x3F}, /* U */
  {0x1F,0x20,0x40,0x20,0x1F}, /* V */
  {0x3F,0x40,0x38,0x40,0x3F}, /* W */
  {0x63,0x14,0x08,0x14,0x63}, /* X */
  {0x03,0x04,0x78,0x04,0x03}, /* Y */
  {0x61,0x59,0x49,0x4D,0x43}, /* Z */
  {0x00,0x7F,0x41,0x41,0x00},
  {0x02,0x04,0x08,0x10,0x20},
  {0x00,0x41,0x41,0x7F,0x00},
  {0x04,0x02,0x01,0x02,0x04},
  {0x40,0x40,0x40,0x40,0x40},
  {0x00,0x01,0x02,0x04,0x00},
  {0x20,0x54,0x54,0x54,0x78},
  {0x7F,0x48,0x44,0x44,0x38},
  {0x38,0x44,0x44,0x44,0x20},
  {0x38,0x44,0x44,0x48,0x7F},
  {0x38,0x54,0x54,0x54,0x18},
  {0x08,0x7E,0x09,0x01,0x02},
  {0x0C,0x52,0x52,0x52,0x3E},
  {0x7F,0x08,0x04,0x04,0x78},
  {0x00,0x44,0x7D,0x40,0x00},
  {0x20,0x40,0x44,0x3D,0x00},
  {0x7F,0x10,0x28,0x44,0x00},
  {0x00,0x41,0x7F,0x40,0x00},
  {0x7C,0x04,0x18,0x04,0x78},
  {0x7C,0x08,0x04,0x04,0x78},
  {0x38,0x44,0x44,0x44,0x38},
  {0x7C,0x14,0x14,0x14,0x08},
  {0x08,0x14,0x14,0x18,0x7C},
  {0x7C,0x08,0x04,0x04,0x08},
  {0x48,0x54,0x54,0x54,0x20},
  {0x04,0x3F,0x44,0x40,0x20},
  {0x3C,0x40,0x40,0x20,0x7C},
  {0x1C,0x20,0x40,0x20,0x1C},
  {0x3C,0x40,0x30,0x40,0x3C},
  {0x44,0x28,0x10,0x28,0x44},
  {0x0C,0x50,0x50,0x50,0x3C},
  {0x44,0x64,0x54,0x4C,0x44},
  {0x00,0x06,0x09,0x09,0x06} /* degree */
};
static HAL_StatusTypeDef OLED_Command(uint8_t cmd)
{
  uint8_t data[2] = {0x00, cmd};
  return HAL_I2C_Master_Transmit(&hi2c1, oled_addr, data, sizeof(data), 100);
}
/* Portrait framebuffer: 64 x 128 logical pixels. */
#define OLED_ROTATE_CLOCKWISE 1
static uint8_t oled_buffer[1024];
/* What the OLED shows now. Only the differences are sent, so a small
 * animation needs a few milliseconds instead of 100 ms. */
static uint8_t oled_sent[1024];
static uint8_t oled_dirty = 0xFFU;       /* 1 bit for each part: send it completely */
static uint8_t oled_statusWorks = 0;     /* 1 = the OLED can say if it is on */
static void OLED_FreeBus(void);
static void OLED_ClearBuffer(void)
{
    for (unsigned i = 0; i < sizeof(oled_buffer); i++) oled_buffer[i] = 0;
}
static void OLED_Pixel(int x, int y)
{
    if (x < 0 || x >= 64 || y < 0 || y >= 128) return;
#if OLED_ROTATE_CLOCKWISE
    int px = 127-y, py = x;
#else
    int px = y, py = 63-x;
#endif
    oled_buffer[px + (py/8)*128] |= (uint8_t)(1U << (py%8));
}
/* Draw text. scale 1 = 5x7 pixels, scale 2 = 10x14 pixels. */
static void OLED_TextScaled(int x, int y, const char *text, int scale)
{
    while (*text) {
        if (*text >= FONT_FIRST && *text <= FONT_LAST) {
            const uint8_t *glyph = oled_font[*text - FONT_FIRST];
            for (int c=0;c<5*scale;c++)
                for (int r=0;r<7*scale;r++)
                    if (glyph[c/scale] & (1U<<(r/scale))) OLED_Pixel(x+c,y+r);
        }
        x+=6*scale; text++;
    }
}
static void OLED_Text(int x, int y, const char *text)
{
    OLED_TextScaled(x, y, text, 1);
}
static void OLED_Line(int x0,int y0,int x1,int y1)
{
    int dx=x1>x0?x1-x0:x0-x1, dy=y1>y0?y0-y1:y1-y0;
    int sx=x0<x1?1:-1, sy=y0<y1?1:-1, err=dx+dy;
    for (;;) {
        OLED_Pixel(x0,y0);
        if (x0==x1 && y0==y1) break;
        int e2=2*err;
        if(e2>=dy){err+=dy;x0+=sx;}
        if(e2<=dx){err+=dx;y0+=sy;}
    }
}
/* Change black to white and white to black between two rows */
static void OLED_InvertRows(int y0, int y1)
{
    for (int y=y0;y<=y1;y++)
        for (int x=0;x<64;x++)
            oled_buffer[127-y + (x/8)*128] ^= (uint8_t)(1U << (x%8));
}
/* Text in the middle of the screen */
static void OLED_Centered(int y, const char *text, int scale)
{
    OLED_TextScaled((64 + scale - 6*scale*(int)strlen(text))/2, y, text, scale);
}
/* Logo: the first "sides" lines of the shield (8 = complete).
 * sign: 0 = empty, 1 = half check mark, 2 = check mark, 3 = "!" */
static void OLED_Shield(int sides, int sign)
{
    static const uint8_t point[9][2] = {
        {32,26},{49,33},{49,48},{43,57},{32,65},{21,57},{15,48},{15,33},{32,26}
    };
    for (int i=0;i<sides && i<8;i++)
        OLED_Line(point[i][0],point[i][1],point[i+1][0],point[i+1][1]);
    for (int i=0;i<2;i++) {              /* two lines wide */
        if (sign==1 || sign==2) OLED_Line(23,45+i,29,51+i);
        if (sign==2) OLED_Line(29,51+i,42,37+i);
        if (sign==3) { OLED_Line(32+i,36,32+i,48); OLED_Line(32+i,52,32+i,53); }
    }
}
static void OLED_ProgressBar(int progress)
{
    OLED_Line(5,116,58,116); OLED_Line(5,126,58,126);
    OLED_Line(5,116,5,126); OLED_Line(58,116,58,126);
    for(int x=7;x<7+50*progress/100;x++)
        OLED_Line(x,118,x,124);
}
/* Small wheel with three blades. It turns when "step" increases. */
static void OLED_Wheel(int cx, int cy, uint32_t step)
{
    static const int8_t dir[12][2] = {
        {0,-5},{2,-4},{4,-2},{5,0},{4,2},{2,4},{0,5},{-2,4},{-4,2},{-5,0},{-4,-2},{-2,-4}
    };
    static const int8_t ring[8][2] = {
        {-2,-6},{2,-6},{6,-2},{6,2},{2,6},{-2,6},{-6,2},{-6,-2}
    };
    for (int i=0;i<8;i++)
        OLED_Line(cx+ring[i][0],cy+ring[i][1],cx+ring[(i+1)%8][0],cy+ring[(i+1)%8][1]);
    for (uint32_t i=0;i<3U;i++) {
        const int8_t *d = dir[(step + 4U*i) % 12U];
        OLED_Line(cx,cy,cx+d[0],cy+d[1]);
    }
}
/* One transfer to the OLED. After an error the bus is made free again, but the
 * OLED is not restarted: the next frame simply sends this part again. */
static HAL_StatusTypeDef OLED_Send(uint8_t *data, uint16_t count)
{
    if(HAL_I2C_Master_Transmit(&hi2c1,oled_addr,data,count,50)==HAL_OK)
        return HAL_OK;
    OLED_Errors++;
    OLED_FreeBus();
    return HAL_ERROR;
}
/* Send the columns first..last of one part of the picture ("page") */
static HAL_StatusTypeDef OLED_SendPage(int page, int first, int last)
{
    uint8_t data[129];
    int count=last-first+1;
    int column=first+(OLED_IS_SH1106?2:0);
    /* The complete position in one transfer, so it cannot be cut in pieces.
     * 0xE3 does nothing, it only ends a command that was disturbed before. */
    uint8_t place[5]={0x00,0xE3,(uint8_t)(0xB0|page),
                      (uint8_t)(column&0x0F),(uint8_t)(0x10|(column>>4))};
    data[0]=0x40;
    memcpy(&data[1],&oled_buffer[page*128+first],(size_t)count);
    if(OLED_Send(place,sizeof(place))!=HAL_OK) return HAL_ERROR;
    if(OLED_Send(data,(uint16_t)(count+1))!=HAL_OK) return HAL_ERROR;
    memcpy(&oled_sent[page*128+first],&oled_buffer[page*128+first],(size_t)count);
    return HAL_OK;
}
/* Send the picture: the marked parts completely, in the other parts only the
 * columns between the first and the last difference */
static HAL_StatusTypeDef OLED_Update(void)
{
    uint8_t errors=0;
    for(int page=0;page<8 && errors<2U;page++) {
        const uint8_t *now=&oled_buffer[page*128];
        const uint8_t *sent=&oled_sent[page*128];
        uint8_t bit=(uint8_t)(1U<<page);
        int first=0, last=127;
        if((oled_dirty&bit)==0U) {
            while(first<128 && now[first]==sent[first]) first++;
            if(first==128) continue;     /* nothing changed here */
            while(now[last]==sent[last]) last--;
        }
        if(OLED_SendPage(page,first,last)==HAL_OK)
            oled_dirty&=(uint8_t)~bit;
        else {
            oled_dirty|=bit;             /* unknown now: send it again later */
            errors++;
        }
    }
    return (errors==0U) ? HAL_OK : HAL_ERROR;
}
static HAL_StatusTypeDef OLED_Brightness(uint8_t level)
{
    if(OLED_Command(0x81)!=HAL_OK) return HAL_ERROR;
    return OLED_Command(level);
}
/* First start of the OLED: screen off, all settings, screen on */
#if OLED_IS_SH1106
static const uint8_t oled_init[] = {
    0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
    0xAD, 0x8B, 0xA1, 0xC8, 0xDA, 0x12, 0x81, 0x80,
    0xD9, 0x22, 0xDB, 0x35, 0xA4, 0xA6, 0xAF
  };
#else
static const uint8_t oled_init[] = {
    0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
    0x8D, 0x14, 0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12,
    0x81, 0x7F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
  };
#endif
static HAL_StatusTypeDef OLED_Init(void)
{
  for (unsigned int i = 0; i < sizeof(oled_init); i++)
  {
    if (OLED_Command(oled_init[i]) != HAL_OK) { return HAL_ERROR; }
  }
  oled_dirty = 0xFFU;                    /* the OLED memory is unknown now */
  return OLED_Brightness(0x80);
}
/*
 * Ask the OLED: bit 6 of its answer is 1 when the screen is off.
 * The answer depends on what was sent last: after a command it is the status,
 * but after picture data it is a piece of the picture! So a command that does
 * nothing (0xE3) must come first.
 */
static HAL_StatusTypeDef OLED_ReadOff(uint8_t *isOff)
{
  uint8_t answer = 0;
  if (OLED_Command(0xE3) != HAL_OK)
    return HAL_ERROR;
  if (HAL_I2C_Master_Receive(&hi2c1, oled_addr, &answer, 1U, 20U) != HAL_OK)
  {
    OLED_Errors++;
    OLED_FreeBus();
    return HAL_ERROR;
  }
  *isOff = ((answer & 0x40U) != 0U) ? 1U : 0U;
  return HAL_OK;
}
/* Not every OLED gives a useful answer, so try it once: off and on */
static void OLED_TestStatus(void)
{
  uint8_t whenOff = 0U, whenOn = 1U;
  (void)OLED_Command(0xAE);
  (void)OLED_ReadOff(&whenOff);
  (void)OLED_Command(0xAF);
  (void)OLED_ReadOff(&whenOn);
  oled_statusWorks = (whenOff == 1U && whenOn == 0U) ? 1U : 0U;
}
/* The settings that decide how the picture looks, and "screen on". They do not
 * change anything if they are right already, so nobody sees it. */
static HAL_StatusTypeDef OLED_RepeatSettings(void)
{
  uint8_t list[] = {
    0x00, 0xE3, 0xE3, 0x40, 0xD3, 0x00, 0xA1, 0xC8, 0x81, 0x80, 0xA4, 0xA6, 0xAF
  };
  return OLED_Send(list, sizeof(list));
}
/*
 * After a disturbed transfer the OLED can hold the data line (SDA, PB9) low.
 * Up to 9 clock pulses on SCL (PB8) make it release the line. Then I2C1 is
 * switched off and on. Its settings do not change.
 */
static void OLED_FreeBus(void)
{
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_RESET)
  {
    GPIO_InitTypeDef pin = {0};
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
    pin.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    pin.Mode = GPIO_MODE_OUTPUT_OD;
    pin.Pull = GPIO_NOPULL;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &pin);
    for (uint8_t i = 0; i < 9U; i++)
    {
      if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_SET)
        break;
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
      osDelay(1);
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
      osDelay(1);
    }
    /* STOP condition: SDA goes high while SCL is high */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
    osDelay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    osDelay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    osDelay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    osDelay(1);
    /* Give the pins back to I2C1, same settings as HAL_I2C_MspInit */
    pin.Mode = GPIO_MODE_AF_OD;
    pin.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &pin);
  }
  __HAL_I2C_DISABLE(&hi2c1);
  osDelay(1);
  __HAL_I2C_ENABLE(&hi2c1);
}
/* Find the OLED and start it */
static HAL_StatusTypeDef OLED_Connect(void)
{
  HAL_StatusTypeDef status = HAL_I2C_IsDeviceReady(&hi2c1, (0x3C << 1), 2, 100);
  if (status == HAL_OK)
  {
    oled_addr = (uint16_t)(0x3C << 1);
  }
  else
  {
    status = HAL_I2C_IsDeviceReady(&hi2c1, (0x3D << 1), 2, 100);
    oled_addr = (uint16_t)(0x3D << 1);
  }
  if (status == HAL_OK)
  {
    status = OLED_Init();
    if (status == HAL_OK)
      OLED_TestStatus();
  }
  return status;
}
/* ---------------------------- Loading screen --------------------------- */
/* The checks are real: they wait for the data that comes from Cortex-M4 */
static uint8_t Boot_ItemOK(uint32_t item)
{
  if (!Link_OK) return 0U;
  switch (item)
  {
    case 0:  return 1U;
    case 1:  return (M4_Data.vibrationValid != 0U) ? 1U : 0U;
    case 2:  return (M4_Data.inaValid != 0U) ? 1U : 0U;
    default: return (M4_Data.tempValid != 0U) ? 1U : 0U;
  }
}
/* result: 0 = not checked yet, 1 = OK, 2 = NO */
static HAL_StatusTypeDef OLED_BootFrame(int sides, int sign, const uint8_t *result,
                                        uint32_t active, int progress,
                                        const char *message)
{
  static const char *const name[BOOT_ITEMS] = { "CORE M4", "VIBRAT.", "CURRENT", "TEMP" };
  static const char *const dots[4] = { "", ".", "..", "..." };
  OLED_ClearBuffer();
  OLED_Centered(3, "MACHINE", 1);
  OLED_Centered(14, "GUARD", 1);
  OLED_Shield(sides, sign);
  for (uint32_t i = 0; i < BOOT_ITEMS && i <= active; i++)
  {
    int y = 74 + 10 * (int)i;
    OLED_Text(0, y, name[i]);
    if (result[i] == 0U)
      OLED_Text(46, y, dots[(osKernelGetTickCount() / 150U) % 4U]);
    else
      OLED_Text(53, y, (result[i] == 1U) ? "OK" : "NO");
  }
  if (message == NULL)
  {
    if (sides >= 8)
      OLED_ProgressBar(progress);
  }
  else
  {
    OLED_Centered(118, message, 1);
    OLED_InvertRows(115, 127);
  }
  return OLED_Update();
}
/*
 * Logo, then one real check after the other, then READY or CHECK.
 * MonitorTask is not delayed: the protection already works. If the motor
 * is started now, the loading screen ends at once.
 */
static HAL_StatusTypeDef OLED_BootScreen(void)
{
  uint8_t result[BOOT_ITEMS] = {0};
  uint8_t good = 1;
  uint32_t item = 0;
  int progress = 0;
  for (int sides = 1; sides <= 8; sides++)
  {
    if (OLED_BootFrame(sides, 0, result, 0U, 0, NULL) != HAL_OK) return HAL_ERROR;
    osDelay(BOOT_FRAME_MS);
  }
  uint32_t start = osKernelGetTickCount();
  while (item < BOOT_ITEMS || progress < 100)
  {
    if (System_State != STATE_STOPPED) return HAL_OK;
    uint32_t waited = osKernelGetTickCount() - start;
    if (item < BOOT_ITEMS && waited >= BOOT_ITEM_MIN_MS)
    {
      /* Without Cortex-M4 there is no reason to wait for its sensors */
      uint32_t limit = (item == 0U || Link_OK) ? BOOT_ITEM_MAX_MS : BOOT_ITEM_MIN_MS;
      if (Boot_ItemOK(item))
        result[item] = 1U;
      else if (waited >= limit)
        result[item] = 2U;
      if (result[item] != 0U)
      {
        /* The temperature sensor is optional until it is "installed" */
        if (result[item] == 2U && (item < 3U || TEMPERATURE_INSTALLED))
          good = 0U;
        item++;
        start = osKernelGetTickCount();
      }
    }
    /* The bar follows the finished checks smoothly */
    if (progress < (int)item * 25)
      progress += 5;
    if (OLED_BootFrame(8, 0, result, item, progress, NULL) != HAL_OK) return HAL_ERROR;
    osDelay(BOOT_FRAME_MS);
  }
  for (int sign = 1; sign <= 2; sign++)
  {
    if (OLED_BootFrame(8, good ? sign : 3, result, item, 100,
                       good ? "READY" : "CHECK") != HAL_OK) return HAL_ERROR;
    osDelay(150);
  }
  for (uint32_t wait = 0; wait < (good ? 700U : 1500U); wait += BOOT_FRAME_MS)
  {
    if (System_State != STATE_STOPPED) break;
    osDelay(BOOT_FRAME_MS);
  }
  return HAL_OK;
}
/*
 * Write a number as text with a fixed number of decimals.
 * value is already multiplied: 884 with 3 decimals gives "0.884".
 * The text buffer must hold at least 14 characters.
 */
static void FormatNumber(char *text, int32_t value, int decimals)
{
  char digits[12];
  int count = 0;
  uint32_t rest = (value < 0) ? (uint32_t)(-value) : (uint32_t)value;
  do
  {
    digits[count++] = (char)('0' + (rest % 10U));
    rest /= 10U;
  } while (rest > 0U || count <= decimals);
  if (value < 0)
    *text++ = '-';
  while (count > 0)
  {
    if (count == decimals)
      *text++ = '.';
    *text++ = digits[--count];
  }
  *text = '\0';
}
/* Multiply and round to the nearest whole number */
static int32_t ScaleAndRound(float value, float factor)
{
  float scaled = value * factor;
  return (int32_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
}
/* ------------------------------- OLED pages ------------------------------ */
/* Letters with a free width. Every number is one column, bit 0 = top. */
typedef struct
{
  char symbol;
  uint8_t width;
  uint32_t column[19];
} Glyph_t;
/* Big numbers, 20 pixels high (Liberation Sans Narrow Bold) */
static const Glyph_t oled_bigFont[] = {
  { '0', 11, { 0x07FE0, 0x3FFFC, 0x7FFFE, 0xF801F, 0xE0007, 0xE0007, 0xE0007, 0xF801F, 0x7FFFE, 0x3FFFC, 0x07FE0 } },
  { '1', 10, { 0xE0038, 0xE001C, 0xE001E, 0xE000E, 0xFFFFF, 0xFFFFF, 0xFFFFF, 0xE0000, 0xE0000, 0xE0000 } },
  { '2', 11, { 0xF0038, 0xFC03E, 0xFE03E, 0xFF00F, 0xE7807, 0xE3C07, 0xE1F0F, 0xE0FFE, 0xE07FE, 0xE01F8, 0xE0000 } },
  { '3', 11, { 0x38038, 0x7803C, 0x7C03E, 0xF000F, 0xE0007, 0xE0E07, 0xE0E07, 0xF1F0F, 0x7FBFE, 0x7F9FE, 0x1F0F8 } },
  { '4', 12, { 0x0F000, 0x0FC00, 0x0FF00, 0x0E780, 0x0E3E0, 0x0E0F8, 0x0E03E, 0xFFFFF, 0xFFFFF, 0xFFFFF, 0x0E000, 0x0E000 } },
  { '5', 11, { 0x187C0, 0x787FF, 0x787FF, 0xF070F, 0xE0387, 0xE0387, 0xE0387, 0xF0787, 0x7FF07, 0x3FF07, 0x0FC00 } },
  { '6', 11, { 0x07FE0, 0x3FFF8, 0x7FFFE, 0xF871E, 0xE0307, 0xE0387, 0xE0387, 0xF078F, 0x7FF1E, 0x3FF1C, 0x0FC00 } },
  { '7', 10, { 0x00007, 0x00007, 0xF8007, 0xFF807, 0xFFE07, 0x07FC7, 0x007E7, 0x001FF, 0x0007F, 0x0001F } },
  { '8', 11, { 0x1F078, 0x7FDFE, 0x7FDFE, 0xF0F8F, 0xE0707, 0xE0707, 0xE0707, 0xF0F8F, 0x7FDFE, 0x7FDFE, 0x1F078 } },
  { '9', 11, { 0x183F8, 0x78FFC, 0x78FFE, 0xF1E0F, 0xE1C07, 0xE1C07, 0xF0C07, 0x78E0F, 0x7FFFE, 0x1FFFC, 0x07FE0 } },
  { '%', 18, { 0x003FC, 0x007FE, 0x00E07, 0x80C03, 0xE0E07, 0x787FE, 0x1E3F8, 0x0F800, 0x03E00, 0x00F80, 0x003E0, 0x1FCF8, 0x7FE3E, 0xE070F, 0xC0303, 0xE0700, 0x7FE00, 0x1FC00 } },
  { '-',  6, { 0x03800, 0x03800, 0x03800, 0x03800, 0x03800, 0x03800 } },
};
/* Bold letters for the title: RUN, STOP, WARN, FAULT (DejaVu Sans Bold) */
static const Glyph_t oled_headFont[] = {
  { 'A',  8, { 0x00100, 0x001E0, 0x000FC, 0x0004F, 0x00047, 0x0007E, 0x001F0, 0x00180 } },
  { 'F',  5, { 0x001FF, 0x001FF, 0x00013, 0x00013, 0x00013 } },
  { 'L',  6, { 0x001FF, 0x001FF, 0x00180, 0x00180, 0x00180, 0x00180 } },
  { 'N',  7, { 0x001FF, 0x001FF, 0x0000E, 0x00038, 0x000E0, 0x001FF, 0x001FF } },
  { 'O',  8, { 0x000FE, 0x001FE, 0x00183, 0x00103, 0x00183, 0x001EF, 0x000FE, 0x00038 } },
  { 'P',  6, { 0x001FF, 0x001FF, 0x00033, 0x00033, 0x0003F, 0x0001E } },
  { 'R',  7, { 0x001FF, 0x001FF, 0x00033, 0x00033, 0x000FF, 0x001CE, 0x00100 } },
  { 'S',  6, { 0x0019E, 0x0019F, 0x0011B, 0x001B3, 0x001F3, 0x000E0 } },
  { 'T',  7, { 0x00003, 0x00003, 0x00003, 0x001FF, 0x001FF, 0x00003, 0x00003 } },
  { 'U',  7, { 0x000FF, 0x001FF, 0x00180, 0x00100, 0x00180, 0x001FF, 0x0007F } },
  { 'W', 12, { 0x00001, 0x0003F, 0x001FE, 0x001C0, 0x001F8, 0x0000F, 0x0001F, 0x001F8, 0x001C0, 0x001FE, 0x0001F, 0x00001 } },
};
/* Draws the text (draw = 1) or only measures it. Returns the width. */
static int OLED_FontText(const Glyph_t *font, int count, int x, int y,
                         const char *text, int gap, int draw)
{
  int start = x;
  for (; *text; text++)
    for (int i = 0; i < count; i++)
      if (font[i].symbol == *text)
      {
        for (int c = 0; draw && c < font[i].width; c++)
          for (int row = 0; row < 24; row++)
            if (font[i].column[c] & (1UL << row))
              OLED_Pixel(x + c, y + row);
        x += font[i].width + gap;
      }
  return x - start - gap;
}
#define FONT_SIZE(font) ((int)(sizeof(font) / sizeof((font)[0])))
static void OLED_BigCentered(int y, const char *text)
{
  int width = OLED_FontText(oled_bigFont, FONT_SIZE(oled_bigFont), 0, 0, text, 2, 0);
  (void)OLED_FontText(oled_bigFont, FONT_SIZE(oled_bigFont), (64 - width) / 2, y, text, 2, 1);
}
static void OLED_Right(int y, const char *text)
{
  OLED_Text(65 - 6 * (int)strlen(text), y, text);
}
static void OLED_Fill(int x0, int y0, int x1, int y1)
{
  for (int y = y0; y <= y1; y++)
    OLED_Line(x0, y, x1, y);
}
static void OLED_Frame(int x0, int y0, int x1, int y1)
{
  OLED_Line(x0, y0, x1, y0);
  OLED_Line(x0, y1, x1, y1);
  OLED_Line(x0, y0, x0, y1);
  OLED_Line(x1, y0, x1, y1);
}
/* Small pictures, 9 rows, bit 8 = left */
typedef enum { ICON_CURRENT = 0, ICON_VIBRATION, ICON_VOLTAGE, ICON_TEMPERATURE } Icon_t;
static void OLED_Icon(int y, Icon_t icon)
{
  static const uint16_t picture[4][9] =
  {
    { 0x030, 0x060, 0x0C0, 0x1F8, 0x030, 0x060, 0x0C0, 0x080, 0x000 },  /* flash */
    { 0x000, 0x020, 0x020, 0x050, 0x151, 0x08A, 0x004, 0x004, 0x000 },  /* wave */
    { 0x000, 0x1FE, 0x102, 0x17B, 0x17B, 0x17B, 0x102, 0x1FE, 0x000 },  /* battery */
    { 0x038, 0x028, 0x028, 0x038, 0x038, 0x07C, 0x07C, 0x07C, 0x038 }   /* thermometer */
  };
  for (int row = 0; row < 9; row++)
    for (int x = 0; x < 9; x++)
      if (picture[icon][row] & (0x100U >> x))
        OLED_Pixel(x, y - 1 + row);
}
/* One measurement: picture, value and unit. alarm = 1: black on white. */
static void OLED_Row(int y, Icon_t icon, uint32_t valid, int32_t value, int decimals,
                     const char *unit, uint32_t alarm)
{
  char text[18] = "--";
  if (valid)
    FormatNumber(text, value, decimals);
  strcat(text, unit);
  OLED_Icon(y, icon);
  OLED_Right(y, text);
  if (alarm)
    OLED_InvertRows(y - 1, y + 7);
}
/* Name of the problem and what is wrong with it */
static const char *CauseName(Cause_t cause)
{
  switch (cause)
  {
    case CAUSE_M4_LOST:     return "Cortex-M4";
    case CAUSE_MPU_LOST:    return "MPU6500";
    case CAUSE_INA_LOST:    return "INA219";
    case CAUSE_VIBRATION:   return "Vibration";
    case CAUSE_CURRENT:     return "Current";
    case CAUSE_TEMP_LOST:   return "LM35";
    case CAUSE_TEMPERATURE: return "Temp.";
    case CAUSE_VOLTAGE:     return "Voltage";
    case CAUSE_MOTOR_OPEN:  return "Motor";
    default:                return "";
  }
}
static const char *CauseDetail(Cause_t cause)
{
  if (cause == CAUSE_VOLTAGE)
    return "not 5 V";
  if (cause == CAUSE_MOTOR_OPEN)
    return "no current";
  return (cause == CAUSE_VIBRATION || cause == CAUSE_CURRENT || cause == CAUSE_TEMPERATURE)
         ? "too high" : "no signal";
}
/* Page 1: the most important value is big, the measurements are below.
 *   STOP, RUN    = motor power
 *   WARN, FAULT  = the problem, and its measurement is marked */
static void OLED_PageValues(const DisplayStatus_t *s, const SensorSnapshot_t *d)
{
  char text[14];
  if (s->cause != CAUSE_NONE)
  {
    OLED_Line(32, 17, 20, 37);
    OLED_Line(32, 17, 44, 37);
    OLED_Line(20, 37, 44, 37);
    OLED_Line(32, 18, 21, 37);
    OLED_Line(32, 18, 43, 37);
    OLED_Fill(31, 24, 33, 30);
    OLED_Fill(31, 33, 33, 34);
    OLED_Centered(41, CauseName(s->cause), 1);
    OLED_Centered(49, CauseDetail(s->cause), 1);
  }
  else
  {
    OLED_Text(0, 17, (s->state == STATE_STOPPED) ? "Set power" : "Power");
    FormatNumber(text, (int32_t)s->power, 0);
    strcat(text, "%");
    OLED_BigCentered(27, text);
    /* One box for each step of the joystick */
    for (uint32_t i = 0; i < MOTOR_LEVELS; i++)
    {
      int x = 1 + (int)i * 11;
      if (s->power >= MOTOR_MIN_PERCENT + i * MOTOR_STEP_PERCENT)
        OLED_Fill(x, 50, x + 7, 54);
      else
        OLED_Frame(x, 50, x + 7, 54);
    }
  }
  OLED_Line(0, 58, 63, 58);
  OLED_Row(62, ICON_CURRENT, d->inaValid, ScaleAndRound(d->current_mA, 1.0f), 0, " mA",
           s->cause == CAUSE_CURRENT || s->cause == CAUSE_INA_LOST ||
           s->cause == CAUSE_MOTOR_OPEN);
  OLED_Row(72, ICON_VIBRATION, d->vibrationValid, ScaleAndRound(d->vibration_g, 1000.0f), 3,
           " g", s->cause == CAUSE_VIBRATION || s->cause == CAUSE_MPU_LOST);
  OLED_Row(82, ICON_VOLTAGE, d->inaValid, ScaleAndRound(d->busVoltage_V, 100.0f), 2, " V",
           s->cause == CAUSE_VOLTAGE);
  OLED_Row(92, ICON_TEMPERATURE, d->tempValid, ScaleAndRound(d->temperature_C, 10.0f), 1,
           " {C", s->cause == CAUSE_TEMPERATURE || s->cause == CAUSE_TEMP_LOST);
}
/* Value against its limits: the full bar is the fault limit, the small mark is
 * the warning limit. note = text instead of the limits, or NULL. */
static void OLED_Gauge(int y, const char *name, const char *unit, uint32_t valid,
                       float value, float warn, float critical, float factor, int decimals,
                       const char *note)
{
  char text[14];
  OLED_Text(0, y, name);
  OLED_Right(y, unit);
  OLED_Frame(0, y + 9, 63, y + 15);
  if (note != NULL)
  {
    OLED_Centered(y + 18, note, 1);
    return;
  }
  int mark = (int)(warn * 63.0f / critical);
  int width = (value > 0.0f) ? (int)(value * 61.0f / critical) : 0;
  if (width > 61)
    width = 61;
  if (valid && width > 0)
    OLED_Fill(1, y + 10, width, y + 14);
  OLED_Line(mark, y + 8, mark, y + 16);
  FormatNumber(text, ScaleAndRound(warn, factor), decimals);
  int x = mark - 3 * (int)strlen(text);
  OLED_Text((x < 0) ? 0 : x, y + 18, text);
  FormatNumber(text, ScaleAndRound(critical, factor), decimals);
  OLED_Right(y + 18, text);
}
/* Returns 1 if the normal vibration of the chosen speed is already known */
static uint32_t Vibration_GetLimits(float *warn, float *critical);
/* Page 2: where are the measurements between "good" and "fault" */
static void OLED_PageLimits(const DisplayStatus_t *s, const SensorSnapshot_t *d)
{
  float warn = 0.0f, critical = 1.0f;
  uint32_t known = Vibration_GetLimits(&warn, &critical);
  OLED_Gauge(17, "Current", "mA", d->inaValid, d->current_mA,
             CURRENT_WARN_MA, CURRENT_CRITICAL_MA, 1.0f, 0, NULL);
  OLED_Gauge(45, "Vibration", "g", d->vibrationValid, d->vibration_g, warn, critical, 100.0f, 2,
             known ? NULL : ((s->state == STATE_STOPPED) ? "not known" : "learning"));
  OLED_Gauge(73, "Temp.", "{C", d->tempValid, d->temperature_C,
             TEMPERATURE_WARN_C, TEMPERATURE_CRITICAL_C, 1.0f, 0,
             TEMPERATURE_INSTALLED ? NULL : "not active");
}
/* Page 3: what happened since power-on. It stays here after RESET. */
static void OLED_Count(int y, const char *name, uint32_t value)
{
  char text[14];
  FormatNumber(text, (int32_t)value, 0);
  OLED_Text(0, y, name);
  OLED_Right(y, text);
}
static void OLED_PageEvents(uint32_t now)
{
  char text[18];
  uint32_t seconds = (now - LastFault_Tick) / 1000U;
  OLED_Text(0, 17, "Last fault");
  if (Fault_Count > 0U)
  {
    OLED_Centered(30, CauseName(LastFault_Cause), 1);
    OLED_Centered(39, CauseDetail(LastFault_Cause), 1);
    OLED_InvertRows(27, 48);
    FormatNumber(text, (int32_t)((seconds < 100U) ? seconds : seconds / 60U), 0);
    strcat(text, (seconds < 100U) ? " s ago" : " min ago");
    OLED_Right(52, text);
  }
  else
    OLED_Centered(35, "none", 1);
  OLED_Line(0, 62, 63, 62);
  OLED_Count(67, "Faults", Fault_Count);
  OLED_Count(79, "Warnings", Warning_Count);
  OLED_Count(91, "Minutes", now / 60000U);
}
/*
 * Live screen: title, one of the three pages, two message lines, page dots.
 *   s = newest state and messages, d = numbers (they change more slowly)
 * Only the small wheel moves, in RUN. WARN and FAULT are steady and easy to
 * read: the LEDs and the buzzer already call for attention.
 */
static HAL_StatusTypeDef OLED_LiveScreen(const DisplayStatus_t *s,
                                         const SensorSnapshot_t *d, uint32_t now)
{
  static const char *const stateName[4] = { "STOP", "RUN", "WARN", "FAULT" };
  OLED_ClearBuffer();
  (void)OLED_FontText(oled_headFont, FONT_SIZE(oled_headFont), 3, 2, stateName[s->state], 1, 1);
  if (s->state == STATE_STOPPED)
    OLED_Fill(53, 3, 59, 9);                 /* square = stop */
  else if (s->state == STATE_RUN_NORMAL)
    OLED_Wheel(56, 6, now / DISPLAY_FRAME_MS);
  else
  {
    OLED_Fill(56, 3, 57, 7);                 /* "!" */
    OLED_Fill(56, 9, 57, 10);
  }
  OLED_InvertRows(0, 12);
  if (s->page == 1U)
    OLED_PageLimits(s, d);
  else if (s->page == 2U)
    OLED_PageEvents(now);
  else
    OLED_PageValues(s, d);
  OLED_Line(0, 102, 63, 102);
  OLED_Centered(106, s->line1 ? s->line1 : "Starting", 1);
  OLED_Centered(115, s->line2 ? s->line2 : "", 1);
  for (int i = 0; i < (int)DISPLAY_PAGES; i++)
  {
    int x = 25 + 6 * i;
    if (i == (int)s->page)
      OLED_Fill(x, 124, x + 2, 126);
    else
      OLED_Pixel(x + 1, 125);
  }
  return OLED_Update();
}
/* ---------------------------- State machine ---------------------------- */
/* The two motor pins. Done before Cortex-M4 starts, because both cores use
 * port F (Cortex-M4 has the MPU on PF14 and PF15). Until Motor_Init() both
 * pins are released, so the motor stays off. */
static void Motor_InitPins(void)
{
  GPIO_InitTypeDef pin = {0};
  __HAL_RCC_GPIOF_CLK_ENABLE();
  /* PF7: open-drain output. 1 = released, 0 = low */
  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_7, GPIO_PIN_SET);
  pin.Pin = GPIO_PIN_7;
  pin.Mode = GPIO_MODE_OUTPUT_OD;
  pin.Pull = GPIO_NOPULL;
  pin.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &pin);
  /* PF9: belongs to timer 14, which is still off */
  pin.Pin = GPIO_PIN_9;
  pin.Mode = GPIO_MODE_AF_PP;
  pin.Alternate = GPIO_AF9_TIM14;
  HAL_GPIO_Init(GPIOF, &pin);
}
/* Prepare timer 14. The motor stays off. */
static void Motor_Init(void)
{
  __HAL_RCC_TIM14_CLK_ENABLE();
  /* Timer 14 channel 1: PWM mode 1 with 0 %, so the output is low */
  TIM14->CR1 = 0U;
  TIM14->PSC = 0U;
  TIM14->ARR = MOTOR_PWM_PERIOD - 1U;
  TIM14->CCR1 = 0U;
  MODIFY_REG(TIM14->CCMR1, TIM_CCMR1_CC1S | TIM_CCMR1_OC1M | TIM_CCMR1_OC1PE,
             TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1);
  TIM14->EGR = TIM_EGR_UG;
  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_7, GPIO_PIN_RESET);  /* A-1B low for ever */
  TIM14->CCER = TIM_CCER_CC1E;                           /* now PF9 is low too */
  TIM14->CR1 = TIM_CR1_CEN;
}
/* Write the PWM value. 0 = motor off, at once. */
static void Motor_SetPercent(uint32_t percent)
{
  TIM14->CCR1 = (MOTOR_PWM_PERIOD * percent) / 100U;
  Motor_Percent = percent;
}
static volatile uint32_t Motor_Level = MOTOR_FIRST_LEVEL;   /* set by the joystick */
static uint32_t Motor_RunPercent(void)
{
  return MOTOR_MIN_PERCENT + Motor_Level * MOTOR_STEP_PERCENT;
}
/* The real power (PWM) for the power shown on the OLED, see MOTOR_REAL_MIN */
static uint32_t Motor_RealPercent(void)
{
  return MOTOR_REAL_MIN + Motor_Level * (100U - MOTOR_REAL_MIN) / (MOTOR_LEVELS - 1U);
}
static uint32_t Motor_PushFrom = MOTOR_RAMP_FROM;
/* Short full-power push. Motor_Update() makes it stronger step by step and
 * ends it after MOTOR_PUSH_MS. */
static void Motor_Push(uint32_t now)
{
  Motor_StartTick = now;
  /* Already running: go up from there */
  Motor_PushFrom = Motor_Enabled ? Motor_RealPercent() : MOTOR_RAMP_FROM;
  Motor_SetPercent(Motor_PushFrom);
}
/* The only function that switches the motor on or off */
static void Motor_Set(uint8_t enable)
{
  if (!enable)
    Motor_SetPercent(0U);
  else if (!Motor_Enabled)
    Motor_Push(osKernelGetTickCount());
  Motor_Enabled = enable;
}
/* Called by MonitorTask every 20 ms: the power of this moment */
static void Motor_Update(uint32_t now)
{
  uint32_t age = now - Motor_StartTick;
  if (!Motor_Enabled)
    return;
  if (age >= MOTOR_PUSH_MS)
    Motor_SetPercent(Motor_RealPercent());
  else if (age >= MOTOR_RAMP_MS)
    Motor_SetPercent(MOTOR_PUSH_PERCENT);
  else
    Motor_SetPercent(Motor_PushFrom +
                     (MOTOR_PUSH_PERCENT - Motor_PushFrom) * age / MOTOR_RAMP_MS);
}
/*
 * One step of the supervisory state machine: at most one transition.
 * Priority: FAULT, then STOP, then WARN / RECOVER, then START / RESET.
 * Every event that is not listed for a state is ignored.
 */
static Transition_t FSM_Step(SystemState_t *state, const FsmInput_t *in)
{
  switch (*state)
  {
    case STATE_STOPPED:
      if (in->start)
      {
        if (!in->ready)
          return T2_START_REFUSED;
        *state = STATE_RUN_NORMAL;
        return T1_START;
      }
      break;
    case STATE_RUN_NORMAL:
      if (in->fault) { *state = STATE_FAULT_LATCHED; return T6_FAULT; }
      if (in->stop)  { *state = STATE_STOPPED;       return T5_STOP; }
      if (in->warn)  { *state = STATE_RUN_WARNING;   return T3_WARN; }
      break;
    case STATE_RUN_WARNING:
      if (in->fault)   { *state = STATE_FAULT_LATCHED; return T6_FAULT; }
      if (in->stop)    { *state = STATE_STOPPED;       return T5_STOP; }
      if (in->recover) { *state = STATE_RUN_NORMAL;    return T4_RECOVER; }
      break;
    case STATE_FAULT_LATCHED:
      if (in->reset)
      {
        if (!in->clear || !in->atRest)
          return T8_RESET_REFUSED;
        *state = STATE_STOPPED;
        return T7_RESET;
      }
      break;
    default:
      /* Must never happen: go to the safe state */
      *state = STATE_FAULT_LATCHED;
      return T6_FAULT;
  }
  return T_NONE;
}
/* The vibration limits in use, and what was learned */
typedef struct
{
  float warn;
  float release;
  float critical;
  float normal;        /* average vibration when everything is normal */
  float sum;
  uint32_t count;
  uint8_t learned;     /* 1 = "normal" is known until power-off */
} VibrationLimits_t;
/* A faster motor shakes more, so every speed has its own limits and learns
 * them when it is used for the first time */
static VibrationLimits_t VibTable[VIB_GROUPS];
#define VibLimits (VibTable[Motor_Level / VIB_GROUP])
static void Vibration_InitLimits(void)
{
  for (uint32_t i = 0; i < VIB_GROUPS; i++)
  {
    VibTable[i].warn = VIBRATION_WARN_G;
    VibTable[i].release = VIBRATION_RELEASE_G;
    VibTable[i].critical = VIBRATION_CRITICAL_G;
    VibTable[i].learned = 0;
  }
}
static uint32_t Vibration_GetLimits(float *warn, float *critical)
{
  *warn = VibLimits.warn;
  *critical = VibLimits.critical;
  return VibLimits.learned;
}
static float Between(float value, float low, float high)
{
  if (value < low)
    return low;
  return (value > high) ? high : value;
}
/* Called every 20 ms in RUN until "normal" is known. runTime = time in RUN
 * with this speed.
 * Returns 1 once, when the learning is finished. */
static uint8_t Vibration_Learn(float vibration, uint32_t runTime)
{
  if (runTime < LEARN_WAIT_MS)
  {
    VibLimits.sum = 0.0f;
    VibLimits.count = 0U;
    return 0U;
  }
  VibLimits.sum += vibration;
  VibLimits.count++;
  if (runTime < LEARN_WAIT_MS + LEARN_TIME_MS)
    return 0U;
  VibLimits.normal = VibLimits.sum / (float)VibLimits.count;
  VibLimits.warn = Between(VibLimits.normal * 1.7f + 0.03f,
                           VIBRATION_WARN_G, VIBRATION_MAX_G * 0.8f);
  VibLimits.release = Between(VibLimits.normal * 1.35f + 0.02f,
                              VIBRATION_RELEASE_G, VIBRATION_MAX_G * 0.7f);
  VibLimits.critical = Between(VibLimits.normal * 3.0f + 0.10f,
                               VIBRATION_CRITICAL_G, VIBRATION_MAX_G);
  VibLimits.learned = 1;
  return 1U;
}
/*
 * Voltage and temperature do not jump in reality. A value that is critical only
 * for a moment is noise or a short dip, so it is moved just inside the limit
 * until it has lasted long enough. starting = 1: the motor starts now, and the
 * voltage dip of the start current is normal.
 */
static void IgnoreShortPeaks(SensorSnapshot_t *d, uint8_t starting, uint32_t now)
{
  static uint32_t voltageOkTick = 0U;
  static uint32_t temperatureOkTick = 0U;
  if (starting)
    d->busVoltage_V = VOLTAGE_NOMINAL_V;
  if (!d->inaValid || (d->busVoltage_V > VOLTAGE_CRITICAL_LOW_V &&
                       d->busVoltage_V < VOLTAGE_CRITICAL_HIGH_V))
    voltageOkTick = now;
  else if ((now - voltageOkTick) < VOLTAGE_CONFIRM_MS)
    d->busVoltage_V = (d->busVoltage_V < VOLTAGE_NOMINAL_V)
                      ? VOLTAGE_CRITICAL_LOW_V + 0.01f : VOLTAGE_CRITICAL_HIGH_V - 0.01f;
  if (!d->tempValid || d->temperature_C < TEMPERATURE_CRITICAL_C)
    temperatureOkTick = now;
  else if ((now - temperatureOkTick) < TEMPERATURE_CONFIRM_MS)
    d->temperature_C = TEMPERATURE_CRITICAL_C - 0.1f;
}
/* Returns 1 if the motor is on, but took almost no current for 1 second */
static uint8_t Motor_IsOpen(const SensorSnapshot_t *d, uint8_t starting, uint32_t now)
{
  static uint32_t currentOkTick = 0U;
  float current = (d->current_mA < 0.0f) ? -d->current_mA : d->current_mA;
  if (!Motor_Enabled || starting || !d->inaValid || !(current < MOTOR_OPEN_MA))
    currentOkTick = now;
  return ((now - currentOkTick) >= MOTOR_OPEN_MS) ? 1U : 0U;
}
/* Critical condition or missing data. "!(a < b)" is also true for NaN. */
static Cause_t FindCriticalCause(const SensorSnapshot_t *d, uint8_t linkOK,
                                 float vibrationLimit, uint8_t motorOpen)
{
  float current = (d->current_mA < 0.0f) ? -d->current_mA : d->current_mA;
  if (!linkOK)                                    return CAUSE_M4_LOST;
  if (!d->mpuValid || !d->vibrationValid)         return CAUSE_MPU_LOST;
  if (!d->inaValid)                               return CAUSE_INA_LOST;
  if (!(d->vibration_g < vibrationLimit))         return CAUSE_VIBRATION;
  if (!(current < CURRENT_CRITICAL_MA))           return CAUSE_CURRENT;
  if (!(d->busVoltage_V > VOLTAGE_CRITICAL_LOW_V &&
        d->busVoltage_V < VOLTAGE_CRITICAL_HIGH_V)) return CAUSE_VOLTAGE;
  if (motorOpen)                                  return CAUSE_MOTOR_OPEN;
  if (TEMPERATURE_INSTALLED)
  {
    if (!d->tempValid)                            return CAUSE_TEMP_LOST;
    if (!(d->temperature_C < TEMPERATURE_CRITICAL_C)) return CAUSE_TEMPERATURE;
  }
  return CAUSE_NONE;
}
/* Value above the given limits (used for warning and for release) */
static Cause_t FindWarningCause(const SensorSnapshot_t *d,
                                float vibrationLimit, float currentLimit,
                                float temperatureLimit,
                                float voltageLow, float voltageHigh)
{
  float current = (d->current_mA < 0.0f) ? -d->current_mA : d->current_mA;
  if (!(d->vibration_g < vibrationLimit))         return CAUSE_VIBRATION;
  if (!(current < currentLimit))                  return CAUSE_CURRENT;
  if (!(d->busVoltage_V > voltageLow && d->busVoltage_V < voltageHigh))
    return CAUSE_VOLTAGE;
  if (TEMPERATURE_INSTALLED && !(d->temperature_C < temperatureLimit))
    return CAUSE_TEMPERATURE;
  return CAUSE_NONE;
}
static const char *CauseText(Cause_t cause)
{
  switch (cause)
  {
    case CAUSE_M4_LOST:   return "M4 LOST";
    case CAUSE_MPU_LOST:  return "MPU LOST";
    case CAUSE_INA_LOST:  return "INA LOST";
    case CAUSE_VIBRATION: return "VIBRATION";
    case CAUSE_CURRENT:   return "CURRENT";
    case CAUSE_TEMP_LOST: return "TEMP LOST";
    case CAUSE_TEMPERATURE: return "TOO HOT";
    case CAUSE_VOLTAGE:   return "VOLTAGE";
    case CAUSE_MOTOR_OPEN: return "MOTOR DISCONNECTED";
    default:              return "";
  }
}
/* ------------------------------ Serial log ----------------------------- */
static const char *StateText(SystemState_t state)
{
  switch (state)
  {
    case STATE_STOPPED:       return "STOPPED";
    case STATE_RUN_NORMAL:    return "RUN_NORMAL";
    case STATE_RUN_WARNING:   return "RUN_WARNING";
    case STATE_FAULT_LATCHED: return "FAULT_LATCHED";
    default:                  return "?";
  }
}
/* Send text to the PC. Used only by LogTask. */
static void Log_Send(const char *text)
{
  (void)HAL_UART_Transmit(&hcom_uart[COM1], (const uint8_t *)text,
                          (uint16_t)strlen(text), 200);
}
/* One transition, for example:
 * [12.345 s] T6: RUN_NORMAL -> FAULT_LATCHED (MPU LOST) */
static void Log_Event(const LogEvent_t *e)
{
  char line[112];
  char time[14];
  FormatNumber(time, (int32_t)e->time_ms, 3);
  const char *cause = CauseText(e->cause);
  (void)snprintf(line, sizeof(line), "[%s s] T%u: %s -> %s%s%s%s%s\r\n", time,
                 (unsigned)e->transition, StateText(e->from), StateText(e->to),
                 (e->transition == T2_START_REFUSED || e->transition == T8_RESET_REFUSED)
                     ? " REFUSED" : "",
                 cause[0] ? " (" : "", cause, cause[0] ? ")" : "");
  Log_Send(line);
}
static const char *TempProblemText(uint32_t problem)
{
  switch (problem)
  {
    case TEMP_NOT_CONNECTED: return "NOT CONNECTED";
    case TEMP_NO_SIGNAL:     return "NO SIGNAL";
    case TEMP_TOO_HIGH:      return "TOO HIGH";
    case TEMP_ADC_ERROR:     return "ADC error";
    default:                 return "--";
  }
}
/* One line with the state and the measurements */
static void Log_Status(const DisplayStatus_t *s)
{
  char line[192];
  char time[14], vibration[14] = "--", voltage[14] = "--", current[14] = "--";
  char temperature[14];
  char limit[14];               /* the vibration warning limit in use */
  const char *temperatureText = TempProblemText(s->data.tempProblem);
  if (s->data.tempValid)
  {
    FormatNumber(temperature, ScaleAndRound(s->data.temperature_C, 10.0f), 1);
    temperatureText = temperature;
  }
  FormatNumber(time, (int32_t)osKernelGetTickCount(), 3);
  FormatNumber(limit, ScaleAndRound(VibLimits.warn, 1000.0f), 3);
  if (s->data.vibrationValid)
    FormatNumber(vibration, ScaleAndRound(s->data.vibration_g, 1000.0f), 3);
  if (s->data.inaValid)
  {
    FormatNumber(voltage, ScaleAndRound(s->data.busVoltage_V, 100.0f), 2);
    FormatNumber(current, ScaleAndRound(s->data.current_mA, 1.0f), 0);
  }
  (void)snprintf(line, sizeof(line),
                 "[%s s] %s motor=%u pwm=%u%% vib=%s/%s g volt=%s V cur=%s mA temp=%s%s glitches=%u\r\n",
                 time, StateText(s->state), (unsigned)Motor_Enabled,
                 (unsigned)Motor_Percent,
                 vibration, limit, voltage, current, temperatureText,
                 s->data.tempValid ? " C" : "", (unsigned)s->data.mpuGlitches);
  Log_Send(line);
}
static const char *JoyText(uint32_t problem)
{
  switch (problem)
  {
    case JOY_OK:               return "OK";
    case JOY_NOT_CONNECTED:    return "NO SIGNAL";
    case JOY_TOO_LOW:          return "LOW, CHECK +5V";
    case JOY_TOO_HIGH:         return "HIGH, CHECK GND";
    case JOY_ADC_ERROR:        return "CONVERTER ERROR";
    case JOY_MEASURING_MIDDLE: return "WAIT";
    default:                   return "?";
  }
}
/* One line per second about the joystick */
static void Log_Joystick(const SensorSnapshot_t *d)
{
  char line[192];
  char position[14], voltage[14], reference[14], positionX[14], voltageX[14];
  FormatNumber(position, d->joyPosition, 1);
  FormatNumber(voltage, (int32_t)d->joyMillivolts, 3);
  FormatNumber(reference, (int32_t)d->joyReference_mV, 3);
  FormatNumber(positionX, d->joyXPosition, 1);
  FormatNumber(voltageX, (int32_t)d->joyXMillivolts, 3);
  (void)snprintf(line, sizeof(line),
                 "  JOY UP/DOWN %s %s%% A1=%s V | LEFT/RIGHT %s %s%% A2=%s V | SW=%u presses=%u | power=%u%% ref=%s V\r\n",
                 JoyText(d->joyProblem), position, voltage,
                 JoyText(d->joyXProblem), positionX, voltageX,
                 (unsigned)d->joySwitch, (unsigned)d->joyPresses,
                 (unsigned)Motor_RunPercent(), reference);
  Log_Send(line);
}
/* Free stack of every task (smallest value since start) and sensor problems */
static void Log_Report(const SensorSnapshot_t *d)
{
  char line[256];
  (void)snprintf(line, sizeof(line),
                 "  STACK FREE (bytes) M7: Monitor=%u Display=%u Default=%u Log=%u\r\n",
                 (unsigned)osThreadGetStackSpace(MonitorTaskHandle),
                 (unsigned)osThreadGetStackSpace(SensorTaskHandle),
                 (unsigned)osThreadGetStackSpace(defaultTaskHandle),
                 (unsigned)osThreadGetStackSpace(LogTaskHandle));
  Log_Send(line);
  (void)snprintf(line, sizeof(line),
                 "  STACK FREE (bytes) M4: MPU=%u INA=%u Publish=%u Temp=%u Joy=%u\r\n",
                 (unsigned)d->stackFreeMpu, (unsigned)d->stackFreeIna,
                 (unsigned)d->stackFreePublish, (unsigned)d->stackFreeTemp,
                 (unsigned)d->stackFreeJoy);
  Log_Send(line);
  (void)snprintf(line, sizeof(line),
                 "  HEAP FREE (bytes) M7: now=%u smallest=%u\r\n",
                 (unsigned)xPortGetFreeHeapSize(),
                 (unsigned)xPortGetMinimumEverFreeHeapSize());
  Log_Send(line);
  (void)snprintf(line, sizeof(line),
                 "  SENSORS MPU: lost=%u glitches=%u power=%u stuck=%u | INA: lost=%u glitches=%u | TEMP: lost=%u | OLED: errors=%u off=%u | JOY: ok=%u pos=%d\r\n",
                 (unsigned)d->mpuErrors, (unsigned)d->mpuGlitches,
                 (unsigned)d->mpuPowerLosses, (unsigned)d->mpuBusStuck,
                 (unsigned)d->inaErrors, (unsigned)d->inaGlitches,
                 (unsigned)d->tempErrors,
                 (unsigned)OLED_Errors, (unsigned)OLED_Restores,
                 (unsigned)d->joyValid, (int)(d->joyPosition / 10));
  Log_Send(line);
}
/*
 * The three LEDs on the breadboard (each one with its own resistor to GND):
 *   green  = normal   D2  (PG14)
 *   yellow = warning  D3  (PE13)
 *   red    = fault    D10 (PD14)
 * They always show the same thing as the three small LEDs of the board.
 */
static void Lamps_Init(void)
{
  GPIO_InitTypeDef pin = {0};
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  /* Write 0 first, so the LEDs do not flash when the pins become outputs */
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_14, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
  pin.Mode = GPIO_MODE_OUTPUT_PP;
  pin.Pull = GPIO_NOPULL;
  pin.Speed = GPIO_SPEED_FREQ_LOW;
  pin.Pin = GPIO_PIN_14;
  HAL_GPIO_Init(GPIOG, &pin);
  HAL_GPIO_Init(GPIOD, &pin);
  pin.Pin = GPIO_PIN_13;
  HAL_GPIO_Init(GPIOE, &pin);
}
/* PF8 (CN9 pin 24): input with pull-up and interrupt when it goes to 0. The
 * interrupt is enabled later, when the queue exists. */
static void Button2_InitPin(void)
{
  GPIO_InitTypeDef pin = {0};
  __HAL_RCC_GPIOF_CLK_ENABLE();
  pin.Pin = GPIO_PIN_8;
  pin.Mode = GPIO_MODE_IT_FALLING;
  pin.Pull = GPIO_PULLUP;
  pin.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &pin);
}
/* One button: what we must remember between two checks */
typedef struct
{
  uint8_t pending;     /* an interrupt came, wait for the end of the bounce */
  uint8_t released;    /* 1 = a new press is possible */
  uint32_t tick;       /* last change */
} Button_t;
/* Gives 1 once for every real press, and ignores contact bounce */
static uint8_t Button_Pressed(Button_t *b, uint8_t interrupt, uint8_t down, uint32_t now)
{
  if (interrupt && b->released && !b->pending)
  {
    b->pending = 1;
    b->tick = now;
  }
  if (b->pending)
  {
    if ((now - b->tick) >= BUTTON_DEBOUNCE_MS)
    {
      b->pending = 0;
      if (down)
      {
        b->released = 0;
        b->tick = now;
        return 1U;
      }
    }
  }
  else if (!b->released)
  {
    /* A new press is possible only after a clean release */
    if (down)
      b->tick = now;
    else if ((now - b->tick) >= BUTTON_DEBOUNCE_MS)
      b->released = 1;
  }
  return 0U;
}
/* D11 (PB5) belongs to timer 3 and D13 (PA5) to timer 2. Done before Cortex-M4
 * starts, because both cores use the ports A and B. */
static void Buzzer_InitPin(void)
{
  GPIO_InitTypeDef pin = {0};
  __HAL_RCC_GPIOB_CLK_ENABLE();
  pin.Pin = GPIO_PIN_5;
  pin.Mode = GPIO_MODE_AF_PP;
  pin.Pull = GPIO_NOPULL;
  pin.Speed = GPIO_SPEED_FREQ_LOW;
  pin.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOB, &pin);
  __HAL_RCC_GPIOA_CLK_ENABLE();
  pin.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOA, &pin);                       /* PA5, also pin number 5 */
}
/* Timer 3 and timer 2 make the tone together. They start quiet: both legs of
 * the buzzer have the same level. */
#define BUZZER_LEG2_QUIET     0xFFFFFFFFUL          /* never reached = always 0 */
/* D13 changes 40 us after D11. In this time both legs are equal and the current
 * of the buzzer coil dies out through D11. Pin PA5 (D13) must not get any
 * current back (datasheet: injected current 0 mA). */
#define BUZZER_LEG2_DELAY_US  40U
static void Buzzer_InitTimer(void)
{
  __HAL_RCC_TIM3_CLK_ENABLE();
  TIM3->CR1 = 0U;
  TIM3->PSC = 64U - 1U;                             /* 64 MHz / 64 = 1 MHz */
  TIM3->ARR = 499U;
  TIM3->CCR2 = 0U;                                  /* 0 % = quiet */
  MODIFY_REG(TIM3->CCMR1, TIM_CCMR1_CC2S | TIM_CCMR1_OC2M | TIM_CCMR1_OC2PE,
             TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1);  /* PWM mode 1 */
  TIM3->CCER = TIM_CCER_CC2E | (BUZZER_QUIET_LEVEL ? TIM_CCER_CC2P : 0U);
  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->CR1 = 0U;
  TIM2->PSC = 64U - 1U;                             /* the same speed as timer 3 */
  TIM2->ARR = 499U;
  TIM2->CCR1 = BUZZER_LEG2_QUIET;
  MODIFY_REG(TIM2->CCMR1, TIM_CCMR1_CC1S | TIM_CCMR1_OC1M | TIM_CCMR1_OC1PE,
             TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_0);  /* PWM mode 2 = opposite */
  TIM2->CCER = TIM_CCER_CC1E | (BUZZER_QUIET_LEVEL ? TIM_CCER_CC1P : 0U);
  TIM3->EGR = TIM_EGR_UG;
  TIM2->EGR = TIM_EGR_UG;
  TIM3->CR1 = TIM_CR1_CEN;
  TIM2->CR1 = TIM_CR1_CEN;
}
/* One note: tone in Hz (0 = silence) and length in ms. Length 0 = the end. */
typedef struct
{
  uint16_t hz;
  uint16_t ms;
} Note_t;
/* All notes are between 2 and 3.2 kHz, where a small buzzer is loudest. A note
 * shorter than about 0.2 s sounds weaker to the ear, so important notes are
 * longer. */
/* Power-on: three notes going up, "I am ready" */
static const Note_t SOUND_READY[]   = { {2093, 120}, {0, 20}, {2637, 120}, {0, 20}, {3136, 260}, {0, 0} };
/* Motor starts: up. Motor stops: down. */
static const Note_t SOUND_START[]   = { {2349, 120}, {0, 20}, {3136, 220}, {0, 0} };
static const Note_t SOUND_STOP[]    = { {3136, 120}, {0, 20}, {2349, 220}, {0, 0} };
/* Fault cleared by the button */
static const Note_t SOUND_RESET[]   = { {2637, 100}, {0, 40}, {2637, 100}, {0, 40}, {3136, 240}, {0, 0} };
/* Everything is normal again, or the learning is finished */
static const Note_t SOUND_OK[]      = { {2637, 120}, {0, 20}, {3136, 200}, {0, 0} };
/* The start is refused: two equal low notes */
static const Note_t SOUND_REFUSED[] = { {2093, 180}, {0, 80}, {2093, 220}, {0, 0} };
/* Warning: a clear "ding-dong" every 3.5 s */
static const Note_t SOUND_WARN[]    = { {2637, 220}, {0, 20}, {2093, 320}, {0, 2940}, {0, 0} };
/* Fault: a siren that goes up and down without a pause. It passes through all
 * tones from 2 to 3.2 kHz, so it always meets the loudest tone of the buzzer. */
#define SIREN_UP    {2000, 20}, {2110, 20}, {2220, 20}, {2340, 20}, {2470, 20}, \
                    {2600, 20}, {2740, 20}, {2890, 20}, {3040, 20}, {3200, 20}
#define SIREN_DOWN  {3040, 20}, {2890, 20}, {2740, 20}, {2600, 20}, {2470, 20}, \
                    {2340, 20}, {2220, 20}, {2110, 20}
static const Note_t SOUND_FAULT[]   = { SIREN_UP, SIREN_DOWN, {0, 0} };
/* After 4 s: the siren two times, every 3 s */
static const Note_t SOUND_FAULT2[]  = { SIREN_UP, SIREN_DOWN, SIREN_UP, SIREN_DOWN, {0, 2280}, {0, 0} };
/* The sound that plays now. Used by MonitorTask only. */
static struct
{
  const Note_t *first;
  const Note_t *note;        /* NULL = nothing plays */
  uint8_t repeat;
  uint32_t tick;             /* start of the present note */
} Sound;
static void Sound_Note(uint32_t hz)
{
  uint32_t period = (hz == 0U) ? 500U : (1000000U / hz);
  uint32_t leg1 = 0U;                               /* 0 = the leg stays at 0 */
  uint32_t leg2 = BUZZER_LEG2_QUIET;
  if (hz != 0U)
  {
    /* Passive buzzer: 50 % square wave on both legs, one is the opposite of
     * the other. Active buzzer: the first leg is simply "on". */
    leg1 = BUZZER_ACTIVE ? period : period / 2U;
    leg2 = BUZZER_ACTIVE ? BUZZER_LEG2_QUIET : period / 2U;
  }
  /* Both timers must begin at the same moment, so nothing may interrupt */
  taskENTER_CRITICAL();
  TIM3->ARR = period - 1U;
  TIM2->ARR = period - 1U;
  TIM3->CCR2 = leg1;
  TIM2->CCR1 = leg2;
  TIM3->EGR = TIM_EGR_UG;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->CNT = period - BUZZER_LEG2_DELAY_US;        /* timer 2 follows 40 us later */
  taskEXIT_CRITICAL();
}
/* Starts a sound and returns at once. repeat = 1: until another sound. */
static void Sound_Play(const Note_t *notes, uint8_t repeat, uint32_t now)
{
  Sound.first = notes;
  Sound.note = notes;
  Sound.repeat = repeat;
  Sound.tick = now;
  Sound_Note(notes->hz);
}
/* Called every 20 ms: goes to the next note when it is time. Never waits. */
static void Sound_Update(uint32_t now)
{
  if (Sound.note == NULL || (now - Sound.tick) < Sound.note->ms)
    return;
  Sound.tick = now;
  Sound.note++;
  if (Sound.note->ms == 0U)
    Sound.note = Sound.repeat ? Sound.first : NULL;
  Sound_Note((Sound.note != NULL) ? Sound.note->hz : 0U);
}
/* The joystick was found, or the stick was pressed */
static const Note_t SOUND_JOY_OK[]  = { {2093, 100}, {2637, 160}, {0, 0} };
/* One short click for each speed step */
static const Note_t SOUND_STEP[]    = { {2637, 60}, {0, 0} };
/* Silence until the next event (the stick was pressed) */
static void Sound_Stop(void)
{
  Sound.first = NULL;
  Sound.note = NULL;
  Sound_Note(0U);
}
/* The sound of each transition of the state machine */
static void Sound_ForTransition(Transition_t transition, uint32_t now)
{
  switch (transition)
  {
    case T1_START:         Sound_Play(SOUND_START, 0U, now);   break;
    case T2_START_REFUSED: Sound_Play(SOUND_REFUSED, 0U, now); break;
    case T3_WARN:          Sound_Play(SOUND_WARN, 1U, now);    break;
    case T4_RECOVER:       Sound_Play(SOUND_OK, 0U, now);      break;
    case T5_STOP:          Sound_Play(SOUND_STOP, 0U, now);    break;
    case T6_FAULT:         Sound_Play(SOUND_FAULT, 1U, now);   break;
    case T7_RESET:         Sound_Play(SOUND_RESET, 0U, now);   break;
    default:               break;      /* reset refused: the alarm continues */
  }
}
/* 1 = on, 0 = off. The board LED and the breadboard LED work together. */
static void Lamps_Set(uint8_t green, uint8_t yellow, uint8_t red)
{
  if (green) BSP_LED_On(LED_GREEN); else BSP_LED_Off(LED_GREEN);
  if (yellow) BSP_LED_On(LED_YELLOW); else BSP_LED_Off(LED_YELLOW);
  if (red) BSP_LED_On(LED_RED); else BSP_LED_Off(LED_RED);
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_14, green ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, yellow ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, red ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
/* Joystick problem for the OLED, 10 characters. NULL = everything is good */
static const char *JoyShortText(uint32_t problem, uint32_t problemX)
{
  if (problem == JOY_OK && problemX == JOY_OK)
    return NULL;
  if (problem == JOY_OK)
    return (problemX == JOY_MEASURING_MIDDLE) ? "Hands off" : "Check VRx";
  switch (problem)
  {
    case JOY_NOT_CONNECTED:    return "Check VRy";
    case JOY_TOO_LOW:          return "Check +5V";
    case JOY_TOO_HIGH:         return "Check GND";
    case JOY_MEASURING_MIDDLE: return "Hands off";
    default:                   return "ADC error";
  }
}
/* All off = STOPPED, green = normal, yellow = warning, red = fault */
static void ShowStateOnLeds(SystemState_t state)
{
  Lamps_Set(state == STATE_RUN_NORMAL, state == STATE_RUN_WARNING,
            state == STATE_FAULT_LATCHED);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */
/* USER CODE BEGIN Boot_Mode_Sequence_0 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
  int32_t timeout;
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_0 */

/* USER CODE BEGIN Boot_Mode_Sequence_1 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
  /* Wait until CPU2 boots and enters in stop mode or timeout*/
  timeout = 0xFFFF;
  while((__HAL_RCC_GET_FLAG(RCC_FLAG_D2CKRDY) != RESET) && (timeout-- > 0));
  if ( timeout < 0 )
  {
  Error_Handler();
  }
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_1 */
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  Shared_Clear();
  Lamps_Init();   /* before Cortex-M4 starts: both cores use port D */
  Buzzer_InitPin();
  Button2_InitPin();
  Motor_InitPins();   /* before Cortex-M4 starts: both cores use port F */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();
/* USER CODE BEGIN Boot_Mode_Sequence_2 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
/* When system initialization is finished, Cortex-M7 will release Cortex-M4 by means of
HSEM notification */
/*HW semaphore Clock enable*/
__HAL_RCC_HSEM_CLK_ENABLE();
/*Take HSEM */
HAL_HSEM_FastTake(HSEM_ID_0);
/*Release HSEM in order to notify the CPU2(CM4)*/
HAL_HSEM_Release(HSEM_ID_0,0);
/* wait until CPU2 wakes up from stop mode */
timeout = 0xFFFF;
while((__HAL_RCC_GET_FLAG(RCC_FLAG_D2CKRDY) == RESET) && (timeout-- > 0));
if ( timeout < 0 )
{
Error_Handler();
}
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_2 */

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  /* Test OLED I2C communication */

  OLED_ACK_3C =
      (HAL_I2C_IsDeviceReady(&hi2c1, 0x3C << 1, 2, 20) == HAL_OK);

  OLED_ACK_3D =
      (HAL_I2C_IsDeviceReady(&hi2c1, 0x3D << 1, 2, 20) == HAL_OK);
  Motor_Init();
  Buzzer_InitTimer();
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of SensorQueue */
  SensorQueueHandle = osMessageQueueNew (8, sizeof(uint32_t), &SensorQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  DisplayQueue = xQueueCreate(1, sizeof(DisplayStatus_t));
  LogQueue = xQueueCreate(LOG_QUEUE_LENGTH, sizeof(LogEvent_t));
  if (DisplayQueue == NULL || LogQueue == NULL)
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of SensorTask */
  SensorTaskHandle = osThreadNew(StartSensorTask, NULL, &SensorTask_attributes);

  /* creation of MonitorTask */
  MonitorTaskHandle = osThreadNew(StartMonitorTask, NULL, &MonitorTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  LogTaskHandle = osThreadNew(StartLogTask, NULL, &LogTask_attributes);
  if (defaultTaskHandle == NULL || SensorTaskHandle == NULL ||
      MonitorTaskHandle == NULL || LogTaskHandle == NULL)
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* The queue exists now, so our button may send events */
  __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_8);
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, BSP_BUTTON_USER_IT_PRIORITY, 0U);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
  /* USER CODE END RTOS_EVENTS */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);
  BSP_LED_Init(LED_YELLOW);
  BSP_LED_Init(LED_RED);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_DIRECT_SMPS_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */
  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */
  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x10707DBC;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */
  /* Ignore noise pulses shorter than 125 ns (8 clocks of 64 MHz) */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 8) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pins : PC1 PC4 PC5 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA1 PA2 PA7 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PA8 PA11 PA12 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_11|GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG2_FS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PG11 PG13 */
  GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/**
 * Log task: prints every transition at once and a status line every second.
 */
void StartLogTask(void *argument)
{
  (void)argument;
  LogEvent_t logEvent;
  DisplayStatus_t status;
  uint32_t lines = 0;
  uint32_t nextStatus = osKernelGetTickCount() + LOG_STATUS_MS;
  Log_Send("\r\nMachineGuard started\r\n");
  for (;;)
  {
    /* Wait for a transition, but not longer than the next status line */
    int32_t wait = (int32_t)(nextStatus - osKernelGetTickCount());
    if (xQueueReceive(LogQueue, &logEvent, (wait > 0) ? (TickType_t)wait : 0) == pdTRUE)
    {
      Log_Event(&logEvent);
      continue;
    }
    if (wait > 0)
      continue;
    nextStatus = osKernelGetTickCount() + LOG_STATUS_MS;
    taskENTER_CRITICAL();
    status.data = M4_Data;
    status.state = System_State;
    taskEXIT_CRITICAL();
    Log_Status(&status);
    if (JOY_LOG && Link_OK)
      Log_Joystick(&status.data);
    if (++lines % LOG_REPORT_EVERY == 0U)
      Log_Report(&status.data);
  }
}
/*
 * Our own button on the breadboard: PF8 (CN9 pin 24) to GND, no resistor.
 * The STM32 holds the pin at 1 (pull-up), so a press reads 0.
 * It does the same as the blue button: START, STOP or RESET.
 */
/* Interrupt of our button. Very short: it only wakes MonitorTask. */
void EXTI9_5_IRQHandler(void)
{
  if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_8) != 0U)
  {
    uint32_t event = EVENT_BUTTON2;
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_8);
    if (SensorQueueHandle != NULL)
      (void)osMessageQueuePut(SensorQueueHandle, &event, 0U, 0U);
  }
}
/**
 * Blue button interrupt (called from EXTI15_10_IRQHandler).
 * Kept very short: it only wakes MonitorTask through the queue.
 */
void BSP_PB_Callback(Button_TypeDef Button)
{
  uint32_t event = EVENT_BUTTON;
  if (Button == BUTTON_USER && SensorQueueHandle != NULL)
  {
    (void)osMessageQueuePut(SensorQueueHandle, &event, 0U, 0U);
  }
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  (void)argument;
  for(;;)
  {
    osDelay(1000); /* This task has no work */
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartSensorTask */
/**
* @brief Function implementing the SensorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSensorTask */
void StartSensorTask(void *argument)
{
  /* USER CODE BEGIN StartSensorTask */
  (void)argument;
  osDelay(100); /* Allow OLED supply to settle. */
  HAL_StatusTypeDef status = OLED_Connect();
  if (status == HAL_OK)
    status = OLED_BootScreen();
  DisplayStatus_t display = {0};
  SensorSnapshot_t numbers = {0};
  uint32_t numbersTick = osKernelGetTickCount() - DISPLAY_NUMBERS_MS;
  uint32_t settingsTick = numbersTick;
  uint32_t lastStartTick = Motor_StartTick;
  uint32_t fails = 0;
  uint32_t page = 0;
  for (;;)
  {
    /* Newest data from MonitorTask; keep the last one if there is none */
    (void)xQueueReceive(DisplayQueue, &display, 0);
    uint32_t now = osKernelGetTickCount();
    /* The start of the motor is the noisiest moment: send nothing, the old
     * picture stays. Then send everything again. */
    if (Motor_Enabled && (now - Motor_StartTick) < DISPLAY_PAUSE_MS)
    {
      osDelay(MONITOR_PERIOD_MS);
      continue;
    }
    if (Motor_StartTick != lastStartTick)
    {
      lastStartTick = Motor_StartTick;
      oled_dirty = 0xFFU;
    }
    if ((now - numbersTick) >= DISPLAY_NUMBERS_MS)
    {
      numbers = display.data;
      numbersTick = now;
    }
    /* Did the OLED switch itself off? Then send the complete picture, and
     * after that the settings with "screen on". */
    uint8_t isOff = 0U;
    if (oled_statusWorks && OLED_ReadOff(&isOff) == HAL_OK && isOff)
    {
      OLED_Restores++;
      oled_dirty = 0xFFU;
    }
    /* Two parts of the picture are always sent again. So a wrong word is
     * repaired in less than half a second. */
    oled_dirty |= (uint8_t)(3U << page);
    page = (page + 2U) % 8U;
    status = OLED_LiveScreen(&display, &numbers, now);
    if (status == HAL_OK)
      fails = 0;
    else if (++fails >= DISPLAY_MAX_FAILS)
    {
      /* No answer for a long time: a loose wire? Connect again. */
      if (OLED_Connect() == HAL_OK)
        fails = 0;
    }
    if (isOff || (now - settingsTick) >= DISPLAY_SETTINGS_MS)
    {
      settingsTick = now;
      (void)OLED_RepeatSettings();
    }
    osDelay(DISPLAY_FRAME_MS);
  }
  /* USER CODE END StartSensorTask */
}

/* USER CODE BEGIN Header_StartMonitorTask */
/**
* @brief Function implementing the MonitorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMonitorTask */
void StartMonitorTask(void *argument)
{
  /* USER CODE BEGIN StartMonitorTask */
  /*
   * Supervisor: receives the sensor data and the button events, runs the
   * state machine and controls the motor and the LEDs.
   * It has the highest priority on Cortex-M7 because it protects the motor.
   */
  (void)argument;
  /* "static": these big structures do not use the stack of this task */
  static SensorSnapshot_t snapshot;     /* newest message from Cortex-M4 */
  static SensorSnapshot_t data;         /* the values used in this step */
  static SensorSnapshot_t checked;      /* the same, without the start current */
  static DisplayStatus_t display;
  SystemState_t state = STATE_STOPPED;
  uint32_t lastNumber = 0;
  uint32_t event = 0;
  uint32_t now = osKernelGetTickCount();
  uint32_t lastNewTick = now;
  uint32_t normalSince = now;       /* last time a value was above "warn" */
  uint32_t aboveReleaseTick = now;  /* last time a value was above "release" */
  uint32_t motorOffTick = now;
  uint32_t refusedTick = now;
  Button_t blueButton = { 0U, 1U, now };
  Button_t ourButton = { 0U, 1U, now };
  uint32_t stateTick = now;         /* start of the present state */
  uint32_t lampTestTick = now;
  Sound_Play(SOUND_READY, 0U, now);
  uint8_t lampTest = 1;             /* 1 = the LED test at power-on is running */
  uint8_t refused = 0;
  Cause_t warningCause = CAUSE_NONE;
  uint32_t warningTick = now;       /* start of the warning */
  uint32_t warningPushes = 0;       /* pushes given during this warning */
  uint8_t pushAfterWarning = 0;
  uint32_t levelTick = now;         /* last change of the speed */
  uint32_t joyTick = now;           /* last step of the joystick */
  uint32_t joySteps = 0;            /* steps since the stick left the middle */
  uint32_t showTick = now;          /* since when the power is shown */
  const char *joyText = NULL;       /* what the stick does now, for the OLED */
  uint32_t joyTextTick = now;
  uint32_t joyOkTick = now;         /* last time the joystick was good */
  uint8_t joyFound = 0;
  uint8_t showPower = 0;            /* 1 = show the new power for 2 s */
  uint32_t joyPresses = 0;
  static char powerText[MOTOR_LEVELS][12];      /* "POWER 50%" ... "POWER 100%" */
  for (uint32_t i = 0; i < MOTOR_LEVELS; i++)
  {
    FormatNumber(&powerText[i][6], (int32_t)(MOTOR_MIN_PERCENT + i * MOTOR_STEP_PERCENT), 0);
    memcpy(powerText[i], "Power ", 6U);
    strcat(powerText[i], "%");
  }
  uint32_t page = 0;                /* page of the OLED */
  uint8_t pageReady = 1;            /* 1 = the stick was let go: next page allowed */
  uint8_t joyClicked = 0;           /* 1 = pressed once, maybe a second press comes */
  uint32_t clickTick = now;
  uint32_t doubleTick = now - JOY_TEXT_MS;
  static const char *const pageText[DISPLAY_PAGES] = { "Values", "Limits", "Events" };
  Vibration_InitLimits();
  Motor_Set(0);
  ShowStateOnLeds(state);
  for(;;)
  {
    /* Sleep until the button interrupt sends an event, or 20 ms */
    osStatus_t received = osMessageQueueGet(SensorQueueHandle, &event, NULL,
                                            MONITOR_PERIOD_MS);
    now = osKernelGetTickCount();

    /* 1. Sensor data from Cortex-M4 */
    if (Shared_Read(&snapshot) && snapshot.number != lastNumber)
    {
      lastNumber = snapshot.number;
      lastNewTick = now;
      M4_Data = snapshot;
      Link_OK = 1;
    }
    else if ((now - lastNewTick) > LINK_TIMEOUT_MS)
    {
      if (Link_OK)
        Link_LostCount++;
      /* Old values must never be used as if they were new */
      Link_OK = 0;
      M4_Data.mpuValid = 0;
      M4_Data.vibrationValid = 0;
      M4_Data.inaValid = 0;
      M4_Data.tempValid = 0;
    }
    data = M4_Data;

    /* 2. The two buttons do the same thing. Each one is checked alone, so if
     * one of them is broken, the other one still works. */
    uint8_t press = 0;
    if (Button_Pressed(&blueButton, received == osOK && event == EVENT_BUTTON,
                       BSP_PB_GetState(BUTTON_USER) != 0, now))
      press = 1;
    if (Button_Pressed(&ourButton, received == osOK && event == EVENT_BUTTON2,
                       HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_8) == GPIO_PIN_RESET, now))
      press = 1;
    if (press)
      Button_Presses++;

    /* 2b. Joystick. Only one direction counts: the one that is pushed more.
     * It can never start the motor and never clear a fault. */
    int32_t joy = (Link_OK && data.joyValid) ? data.joyPosition / 10 : 0;
    int32_t joyX = (Link_OK && data.joyXProblem == JOY_OK) ? data.joyXPosition / 10 : 0;
    if (JOY_REVERSED)
      joy = -joy;
    if (JOY_X_REVERSED)
      joyX = -joyX;
    int32_t push = (joy < 0) ? -joy : joy;
    int32_t pushX = (joyX < 0) ? -joyX : joyX;
    if (pushX > push)
      push = 0;
    else
      pushX = 0;
    /* Up / down: motor power. More power only in STOP and RUN. */
    uint8_t mayChange = (state == STATE_STOPPED || state == STATE_RUN_NORMAL ||
                         (state == STATE_RUN_WARNING && joy < 0 &&
                          warningCause != CAUSE_VIBRATION));
    if (push < JOY_RELEASED)
      joySteps = 0;                        /* let go: the next push acts at once */
    else if (push >= JOY_PUSHED && !data.joySwitch && mayChange &&
             (joySteps == 0U || (now - joyTick) >= JOY_REPEAT_MS))
    {
      joyTick = now;
      joySteps++;
      uint32_t level = Motor_Level;
      if (joy > 0 && level < MOTOR_LEVELS - 1U)
        level++;
      else if (joy < 0 && level > 0U)
        level--;
      if (level != Motor_Level)
      {
        Motor_Level = level;
        levelTick = now;
        if (Sound.note == NULL)
          Sound_Play(SOUND_STEP, 0U, now);
      }
      showTick = now;
      showPower = 1;
    }
    if (showPower && (now - showTick) >= JOY_MESSAGE_MS)
      showPower = 0;
    /* What the person does with the stick, for the green LED and the OLED */
    uint8_t joyUsed = 0;
    if (Link_OK && (data.joySwitch || push >= JOY_RELEASED || pushX >= JOY_RELEASED))
    {
      joyUsed = 1;
      if (data.joySwitch)
      {
        if ((now - doubleTick) >= JOY_TEXT_MS)
        {
          joyText = "Click";
          joyTextTick = now;
        }
      }
      else if (push >= JOY_RELEASED)
      {
        joyText = (joy > 0) ? "Faster" : "Slower";
        joyTextTick = now;
      }
    }
    /* Left / right: one push = one page. Looking is always allowed. */
    if (pushX < JOY_RELEASED)
      pageReady = 1;
    else if (pushX >= JOY_PUSHED && pageReady && !data.joySwitch)
    {
      pageReady = 0;
      page = (page + ((joyX > 0) ? 1U : DISPLAY_PAGES - 1U)) % DISPLAY_PAGES;
      joyText = pageText[page];
      joyTextTick = now;
      if (Sound.note == NULL && state != STATE_FAULT_LATCHED && state != STATE_RUN_WARNING)
        Sound_Play(SOUND_STEP, 0U, now);
    }
    if (joyText != NULL && (now - joyTextTick) >= JOY_TEXT_MS)
      joyText = NULL;
    const char *joyProblem = Link_OK ? JoyShortText(data.joyProblem, data.joyXProblem) : NULL;
    if (Link_OK && joyProblem == NULL)
    {
      joyOkTick = now;
      if (!joyFound && Sound.note == NULL)
      {
        joyFound = 1;
        Sound_Play(SOUND_JOY_OK, 0U, now);
        joyText = "Ready";
        joyTextTick = now;
      }
    }
    uint8_t joyBad = (joyProblem != NULL && (now - joyOkTick) >= JOY_BAD_MS);
    if (joyBad)
      joyFound = 0;                        /* tell it again when it is back */
    /* Press once: the alarm is quiet, the fault itself stays.
     * Press twice (only without an alarm): back to the normal power. */
    if (Link_OK && data.joyPresses != joyPresses)
    {
      uint32_t newPresses = (data.joyPresses > joyPresses) ? data.joyPresses - joyPresses : 0U;
      joyPresses = data.joyPresses;
      if (newPresses == 0U)
        joyClicked = 0;                    /* Cortex-M4 was restarted */
      else if (state == STATE_RUN_WARNING || state == STATE_FAULT_LATCHED)
      {
        joyClicked = 0;
        Sound_Stop();
      }
      else if (newPresses > 1U || (joyClicked && (now - clickTick) <= JOY_DOUBLE_MS))
      {
        joyClicked = 0;
        doubleTick = now;
        if (Motor_Level != MOTOR_FIRST_LEVEL)
        {
          Motor_Level = MOTOR_FIRST_LEVEL;
          levelTick = now;
        }
        Sound_Play(SOUND_JOY_OK, 0U, now);
        joyText = "Back to 70";
        joyTextTick = now;
        showTick = now;
        showPower = 1;
      }
      else
      {
        joyClicked = 1;
        clickTick = now;
      }
    }

    /* 3. Compare the measurements with the limits */
    uint8_t starting = (Motor_Enabled && (now - Motor_StartTick) < MOTOR_START_MS);
    uint8_t motorOpen = Motor_IsOpen(&data, starting, now);
    checked = data;
    if (starting)
      checked.current_mA = 0.0f;    /* normal start current: not a fault */
    IgnoreShortPeaks(&checked, starting, now);
    /* While the motor speeds up, or before "normal" is known, its vibration
     * is not a problem. Only a very strong one is. */
    uint8_t vibrationUnknown = (Motor_Enabled && (!VibLimits.learned ||
                                (now - Motor_StartTick) < LEARN_WAIT_MS ||
                                (now - levelTick) < LEARN_WAIT_MS));
    Cause_t criticalCause = FindCriticalCause(&checked, Link_OK,
        vibrationUnknown ? VIBRATION_MAX_G : VibLimits.critical, motorOpen);
    Cause_t aboveWarn = FindWarningCause(&checked,
        vibrationUnknown ? VIBRATION_MAX_G : VibLimits.warn, CURRENT_WARN_MA,
                                         TEMPERATURE_WARN_C,
                                         VOLTAGE_WARN_LOW_V, VOLTAGE_WARN_HIGH_V);
    if (aboveWarn == CAUSE_NONE || criticalCause != CAUSE_NONE)
      normalSince = now;
    if (FindWarningCause(&data, vibrationUnknown ? VIBRATION_MAX_G : VibLimits.release,
                         CURRENT_RELEASE_MA,
                         TEMPERATURE_RELEASE_C,
                         VOLTAGE_RELEASE_LOW_V, VOLTAGE_RELEASE_HIGH_V) != CAUSE_NONE)
      aboveReleaseTick = now;

    /* 4. One step of the state machine. The one button means START,
     *    STOP or RESET, depending on the state. */
    FsmInput_t in = {0};
    in.fault = (criticalCause != CAUSE_NONE);
    in.clear = (criticalCause == CAUSE_NONE);
    in.ready = (criticalCause == CAUSE_NONE && aboveWarn == CAUSE_NONE);
    in.warn = ((now - normalSince) >= WARN_CONFIRM_MS);
    in.recover = ((now - aboveReleaseTick) >= RECOVER_HOLD_MS);
    in.atRest = (!Motor_Enabled && (now - motorOffTick) >= MOTOR_COAST_MS);
    in.start = (press && state == STATE_STOPPED);
    in.stop = (press && (state == STATE_RUN_NORMAL || state == STATE_RUN_WARNING));
    in.reset = (press && state == STATE_FAULT_LATCHED);
    SystemState_t previousState = state;
    Transition_t transition = FSM_Step(&state, &in);

    /* 5. Actions of the transition. The motor always comes first. */
    if (transition != T_NONE)
    {
      uint8_t run = (state == STATE_RUN_NORMAL || state == STATE_RUN_WARNING);
      if (Motor_Enabled && !run)
        motorOffTick = now;
      Motor_Set(run);
      if (transition == T3_WARN)
      {
        warningCause = aboveWarn;
        Warning_Count++;
        warningTick = now;
        warningPushes = 0;
        /* A push can shake the motor. A vibration warning that comes just
         * after a push must not give a new push, or it would never end. */
        pushAfterWarning = !(aboveWarn == CAUSE_VIBRATION &&
                             (now - Motor_StartTick) < MOTOR_REPUSH_MS);
        /* A push takes a high current, which is wrong for a weak supply */
        if (aboveWarn == CAUSE_VOLTAGE)
          pushAfterWarning = 0U;
      }
      if (transition == T4_RECOVER && pushAfterWarning)
        Motor_Push(now);
      if (transition == T6_FAULT)
      {
        Fault_Cause = criticalCause;
        LastFault_Cause = criticalCause;
        LastFault_Tick = now;
        Fault_Count++;
      }
      if (transition == T7_RESET)
        Fault_Cause = CAUSE_NONE;
      refused = (transition == T2_START_REFUSED || transition == T8_RESET_REFUSED);
      refusedTick = now;
      ShowStateOnLeds(state);
      Sound_ForTransition(transition, now);
      if (state != previousState)
        stateTick = now;
      if (transition == T3_WARN || transition == T6_FAULT)
        page = 0;                          /* an alarm always shows the values */
      System_State = state;
      Last_Transition = (uint32_t)transition;
      /* Tell the log. Never wait: if the queue is full, skip the line. */
      LogEvent_t logEvent = { now, transition, previousState, state, CAUSE_NONE };
      if (transition == T3_WARN)
        logEvent.cause = warningCause;
      else if (transition == T6_FAULT)
        logEvent.cause = Fault_Cause;
      else if (transition == T2_START_REFUSED)
        logEvent.cause = (criticalCause != CAUSE_NONE) ? criticalCause : aboveWarn;
      else if (transition == T8_RESET_REFUSED)
        logEvent.cause = criticalCause;
      (void)xQueueSend(LogQueue, &logEvent, 0);
    }
    /* Blocked motor: try to turn it again, a few times only */
    if (state == STATE_RUN_WARNING && aboveWarn == CAUSE_CURRENT &&
        warningPushes < MOTOR_REPUSH_MAX &&
        (now - warningTick) >= MOTOR_REPUSH_MS &&
        (now - Motor_StartTick) >= MOTOR_REPUSH_MS)
    {
      warningPushes++;
      Motor_Push(now);
    }
    /* First run with this speed: learn the normal vibration of this motor */
    uint32_t steadyTime = now - stateTick;       /* time without any change */
    if ((now - levelTick) < steadyTime)
      steadyTime = now - levelTick;
    if ((now - Motor_StartTick) < steadyTime)
      steadyTime = now - Motor_StartTick;
    if (state == STATE_RUN_NORMAL && !VibLimits.learned &&
        Vibration_Learn(data.vibration_g, steadyTime))
      Sound_Play(SOUND_OK, 0U, now);
    /* An old fault does not need the strong alarm any more */
    if (state == STATE_FAULT_LATCHED && Sound.first == SOUND_FAULT &&
        (now - stateTick) >= BUZZER_FAST_MS)
      Sound_Play(SOUND_FAULT2, 1U, now);
    Sound_Update(now);
    /* LED test at power-on. It never waits, so the protection already works. */
    if (lampTest)
    {
      /* 1 = green, 2 = yellow, 3 = red, 0 = pause */
      static const uint8_t blink[] = { 0, 1, 0, 2, 2, 0, 3, 3, 3 };
      uint32_t step = (now - lampTestTick) / LAMP_BLINK_MS;
      if (state != STATE_STOPPED || step >= sizeof(blink))
      {
        lampTest = 0;
        ShowStateOnLeds(state);
      }
      else
      {
        uint8_t lamp = ((now - lampTestTick) % LAMP_BLINK_MS < LAMP_ON_MS) ? blink[step] : 0U;
        Lamps_Set(lamp == 1U, lamp == 2U, lamp == 3U);
      }
    }
    else if (state == STATE_STOPPED || state == STATE_RUN_NORMAL)
    {
      if (joyUsed)
        Lamps_Set((now / 100U) % 2U == 0U, 0U, 0U);
      else if (joyBad && state == STATE_STOPPED)
        Lamps_Set(0U, (now / 500U) % 2U == 0U, 0U);
      else
        ShowStateOnLeds(state);
    }
    Motor_Update(osKernelGetTickCount());
    if (refused && (now - refusedTick) >= REFUSED_MESSAGE_MS)
      refused = 0;

    /* 6. Text for the display */
    Cause_t notReady = (criticalCause != CAUSE_NONE) ? criticalCause : aboveWarn;
    switch (state)
    {
      case STATE_STOPPED:
        display.line1 = refused ? "Refused" : ((notReady == CAUSE_NONE) ? "Ready" : "Not ready");
        display.line2 = (notReady == CAUSE_NONE) ? "Push start" : CauseName(notReady);
        if (!refused && joyText != NULL)
          display.line1 = joyText;
        if (showPower && !refused)
          display.line2 = powerText[Motor_Level];
        else if (joyBad && !refused && notReady == CAUSE_NONE && (now / 2000U) % 2U == 0U)
        {
          display.line1 = "Joystick";
          display.line2 = joyProblem;
        }
        break;
      case STATE_RUN_NORMAL:
        display.line1 = (joyText != NULL) ? joyText : "Motor on";
        display.line2 = showPower ? powerText[Motor_Level]
                                  : (VibLimits.learned ? "Normal" : "Learning");
        break;
      case STATE_RUN_WARNING:
        display.line1 = showPower ? powerText[Motor_Level] : "Motor on";
        display.line2 = (warningCause == CAUSE_VIBRATION) ? "Check it" :
                        ((warningCause == CAUSE_VOLTAGE) ? "Check 5 V" : "Slow down");
        break;
      default:
        display.line1 = refused ? "Refused" : "Motor off";
        if (criticalCause != CAUSE_NONE)
          display.line2 = refused ? CauseName(criticalCause) : "Not clear";
        else
          display.line2 = in.atRest ? "Push reset" : "Wait";
        break;
    }
    display.data = data;
    display.state = state;
    display.page = page;
    display.power = Motor_RunPercent();
    display.cause = (state == STATE_FAULT_LATCHED) ? Fault_Cause :
                    ((state == STATE_RUN_WARNING) ? warningCause : CAUSE_NONE);
    (void)xQueueOverwrite(DisplayQueue, &display);
  }
  /* USER CODE END StartMonitorTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM7 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */
  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM7)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  TIM14->CCR1 = 0U; /* motor off */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
