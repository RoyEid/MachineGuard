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
#include <math.h>
#include "task.h"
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
/* USER CODE END PTD */
/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DUAL_CORE_BOOT_SYNC_SEQUENCE
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
#ifndef HSEM_ID_0
#define HSEM_ID_0 (0U)
#endif
#endif
#define MPU_ADDRESS_LOW       0x68U
#define MPU_ADDRESS_HIGH      0x69U
#define MPU_WHO_AM_I          0x75U
#define MPU_PWR_MGMT_1        0x6BU
#define MPU_PWR_MGMT_2        0x6CU
#define MPU_ACCEL_CONFIG      0x1CU
#define MPU_ACCEL_CONFIG2     0x1DU
#define MPU_ACCEL_XOUT_H      0x3BU
#define MPU_CONFIG            0x1AU
#define MPU_SMPLRT_DIV        0x19U
#define INA219_ADDRESS        (0x40U << 1)
#define INA219_REG_CONFIG     0x00U
#define INA219_REG_SHUNT      0x01U
#define INA219_REG_BUS        0x02U
/* 32 V range, +/-320 mV shunt range, 12-bit, continuous shunt + bus */
#define INA219_CONFIG_VALUE   0x399FU
/* Resistor on the INA219 module: marked R100 = 0.100 ohm */
#define INA219_SHUNT_OHM      0.100f
/* +/-2 g range: 16384 steps = 1 g */
#define MPU_COUNTS_PER_G      16384.0f
/* Vibration level is calculated over 100 samples = 1 second */
#define VIBRATION_WINDOW      100U
/* Task timing */
#define MPU_SAMPLE_RATE_HZ    100U
#define INA219_SAMPLE_RATE_HZ 10U
#define SENSOR_RETRY_MS       500U
/* A sensor is "lost" only after this many failed readings in a row */
/* The motor makes electrical noise, so the MPU gets more time than before:
 * short disturbances are ignored, a pulled-out wire is still found quickly. */
#define MPU_MAX_FAILS         30U     /* 30 x 10 ms = 0.3 s */
#define INA219_MAX_FAILS      2U      /* 2 x 100 ms */
#define SENSOR_READ_TIMEOUT   10U     /* ms, a normal reading takes about 1 ms */
#define MPU_SMPLRT_VALUE      9U
#define PUBLISH_RATE_HZ       10U
/* Readings older than this are published as invalid */
#define MPU_MAX_AGE_MS        500U
#define INA219_MAX_AGE_MS     300U
/*
 * Temperature sensor: LM35 on pin PA3 (Arduino connector pin A0).
 *   LM35 +VS to 5V, GND to GND, VOUT ---[ 10 kohm ]--- A0
 * The LM35 gives 10 mV for each degree: 25 degrees C = 0.25 V.
 * The 10 kohm resistor protects the pin if the LM35 is wired wrongly.
 */
#define TEMP_PIN_NUMBER       3U
#define TEMP_ADC_CHANNEL      15U
#define TEMP_ADC_SUPPLY_V     3.3f      /* ADC reference voltage */
#define TEMP_V_PER_DEGREE     0.010f
#define TEMP_MIN_V            0.020f    /* 2 degrees C, the LM35 minimum */
#define TEMP_MAX_V            1.100f    /* 110 degrees C */
#define TEMP_SETTLE_MS        2U        /* pin release until measurement */
#define TEMP_PERIOD_MS        500U
#define TEMP_MAX_FAILS        2U        /* 2 x 500 ms */
#define TEMP_MAX_AGE_MS       1500U
#define TEMP_RECOVER_MS       20U       /* after the wire check, before measuring */
/*
 * The mains (50 Hz) disturbs the sensor wire. One measurement every 1 ms for
 * 100 ms covers exactly 5 mains periods, so this disturbance cancels out.
 */
#define TEMP_SAMPLES          100U
#define TEMP_HISTORY          5U        /* the middle one of 5 readings counts */
#define TEMP_SMOOTH           0.3f      /* part of a new reading, 1 = no smoothing */
#define TEMP_FULL_SCALE       65535.0f  /* 16-bit result */
/*
 * Joystick module KY-023 (5 pins):
 *   GND to GND, "+5V" to 3V3 (never 5V!)
 *   VRy to A1 (PC0) = up / down, VRx to A2 (PC3_C) = left / right
 *   SW to A3 (PB1) = press
 * Cortex-M4 only reads it. Cortex-M7 decides what happens with the motor.
 */
#define JOY_Y_PIN             0U        /* PC0 = channel 10 of ADC3 */
#define JOY_Y_CHANNEL         10U
#define JOY_X_PIN             3U        /* PC3_C = channel 1 of ADC3 */
#define JOY_X_CHANNEL         1U
#define JOY_PERIOD_MS         20U
#define JOY_REF_CHANNEL       19U       /* 1.21 V reference inside the STM32 */
#define JOY_FULL_SCALE        65535U    /* 16-bit result = 3.3 V */
#define JOY_SUPPLY_MV         3300U
#define JOY_AVERAGE           8U        /* 8 measurements for each value */
#define JOY_MAX_DIFFERENCE    6000U     /* more: nothing is connected */
/* The middle is different for every joystick, so it is measured at the start:
 * 25 values in a row must be equal (+/- 2 %) and between 35 % and 65 %. */
#define JOY_MIDDLE_LOW        22937U
#define JOY_MIDDLE_HIGH       42598U
#define JOY_MIDDLE_SAMPLES    25U       /* 25 x 20 ms = 0.5 s */
#define JOY_MIDDLE_STEADY     1300U
#define JOY_DEAD_ZONE         20        /* 2.0 %: the stick never rests exactly */
#define JOY_PRESS_SAMPLES     2U        /* 2 x 20 ms: real press, no bounce */
/* Wait for Cortex-M7 to finish its own start-up pin configuration */
#define CM7_GPIO_SETUP_MS     200U
/* USER CODE END PD */
/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */
/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;
I2C_HandleTypeDef hi2c4;
/* Definitions for MPU6050Task */
osThreadId_t MPU6050TaskHandle;
const osThreadAttr_t MPU6050Task_attributes = {
  .name = "MPU6050Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
/*
 * INA219 acquisition task.
 * Lower priority than MPU6050Task because it runs 10 times slower
 * (10 Hz instead of 100 Hz) and can wait a little without losing data.
 */
osThreadId_t INA219TaskHandle;
const osThreadAttr_t INA219Task_attributes = {
  .name = "INA219Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/*
 * Publish task: sends the latest readings to Cortex-M7.
 * Lowest priority of the three because it only copies finished results.
 */
osThreadId_t PublishTaskHandle;
const osThreadAttr_t PublishTask_attributes = {
  .name = "PublishTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/*
 * Temperature task: slow (2 Hz) and not urgent, because a motor needs
 * many seconds to heat up. Same low priority as PublishTask.
 */
osThreadId_t TemperatureTaskHandle;
const osThreadAttr_t TemperatureTask_attributes = {
  .name = "TemperatureTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/*
 * Joystick task: reads the stick 50 times per second. A person moves it
 * slowly, so low priority is enough.
 */
osThreadId_t JoystickTaskHandle;
const osThreadAttr_t JoystickTask_attributes = {
  .name = "JoystickTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* One direction of the stick: up / down, or left / right */
typedef struct
{
    uint32_t pin;                        /* number of the pin on port C */
    uint32_t channel;                    /* channel of ADC3 */
    uint32_t problem;                    /* JOY_xxx number */
    int32_t  position;                   /* -1000 ... +1000 */
    uint32_t millivolts;
    uint32_t middle;                     /* measured middle, 0 = not known yet */
    uint32_t first;                      /* used to find the middle */
    uint32_t sum;
    uint32_t count;
} JoyAxis_t;
volatile JoyAxis_t Joy_Y = { JOY_Y_PIN, JOY_Y_CHANNEL, JOY_MEASURING_MIDDLE, 0, 0, 0, 0, 0, 0 };
volatile JoyAxis_t Joy_X = { JOY_X_PIN, JOY_X_CHANNEL, JOY_MEASURING_MIDDLE, 0, 0, 0, 0, 0, 0 };
volatile uint32_t Joy_Switch = 0;        /* 1 = pressed now */
volatile uint32_t Joy_Reference_mV = 0;  /* about 1210 = the converter works */
volatile uint32_t Joy_Presses = 0;
volatile uint32_t StackFree_Joy = 0;
volatile uint32_t Publish_Count = 0;     /* snapshots sent to Cortex-M7 */
/* Smallest free stack since start-up, in bytes */
volatile uint32_t StackFree_MPU = 0;
volatile uint32_t StackFree_INA = 0;
volatile uint32_t StackFree_Publish = 0;
volatile uint32_t StackFree_Temp = 0;
/* I2C scanner */
volatile uint8_t i2c_found[128] = {0};
volatile uint8_t i2c_count = 0;
volatile uint8_t scan_done = 0;
/* MPU sensor diagnostics */
volatile uint8_t MPU_ID = 0;
volatile uint8_t MPU_OK = 0;
volatile uint8_t MPU_Address = 0;
volatile uint8_t MPU_InitStage = 0;
volatile uint8_t MPU_PWR1 = 0xFF;
volatile uint8_t MPU_PWR2 = 0xFF;
volatile uint8_t MPU_AccelCfg = 0xFF;
volatile uint8_t MPU_AccelCfg2 = 0xFF;
volatile uint8_t MPU_Burst[6] = {0};
volatile int16_t Accel_X_RAW = 0;
volatile int16_t Accel_Y_RAW = 0;
volatile int16_t Accel_Z_RAW = 0;
volatile float Ax = 0.0f;
volatile float Ay = 0.0f;
volatile float Az = 0.0f;
volatile uint32_t MPU_Samples = 0;
volatile uint32_t MPU_ChangedSamples = 0;
volatile uint32_t MPU_Errors = 0;
volatile uint32_t MPU_I2C_Error = 0;
/* Contact problems: these counters show what is going wrong */
volatile uint32_t MPU_Glitches = 0;      /* single failed readings (tolerated) */
volatile uint32_t MPU_PowerLosses = 0;   /* sensor restarted by itself */
volatile uint32_t MPU_BusStuck = 0;      /* SDA line was held low */
/* 1 = Ax/Ay/Az come from a recent good reading, 0 = do not use them */
volatile uint8_t MPU_DataValid = 0;
volatile uint32_t MPU_LastTick = 0;      /* time of last good reading */
/* Vibration level in g (RMS), without gravity, updated once per second */
volatile float Vibration_RMS_g = 0.0f;
volatile uint8_t Vibration_Valid = 0;    /* 1 = calculated from a full window */
volatile uint32_t Vibration_Windows = 0; /* number of windows calculated */
/* INA219 diagnostics */
volatile uint8_t ina219_status = 0;      /* 1 = INA219 found and configured */
volatile uint16_t INA219_Config = 0;
/* 1 = voltages come from a recent good reading, 0 = do not use them */
volatile uint8_t INA219_MeasureOK = 0;
volatile uint32_t INA219_LastTick = 0;   /* time of last good reading */
volatile uint32_t INA219_Samples = 0;
volatile uint32_t INA219_Errors = 0;
volatile uint32_t INA219_I2C_Error = 0;
volatile uint32_t INA219_Glitches = 0;   /* single failed readings (tolerated) */
volatile uint16_t INA219_BusRaw = 0;
volatile int16_t INA219_ShuntRaw = 0;
volatile uint8_t INA219_ConversionReady = 0;
volatile uint8_t INA219_Overflow = 0;
volatile float INA219_Bus_V = 0.0f;
volatile float INA219_Shunt_mV = 0.0f;
volatile float INA219_Current_mA = 0.0f; /* valid when INA219_MeasureOK = 1 */
/* Temperature diagnostics */
volatile uint8_t Temp_Valid = 0;         /* 1 = Temperature_C can be used */
volatile uint32_t Temp_LastTick = 0;     /* time of last good reading */
volatile float Temperature_C = 0.0f;
volatile uint32_t Temp_Problem = TEMP_NOT_CONNECTED;
volatile uint32_t Temp_Errors = 0;       /* times the sensor was lost */
volatile uint32_t Temp_Raw = 0;          /* 0 = 0 V, 65535 = 3.3 V */
volatile float Temp_Noise_C = 0.0f;      /* highest - lowest sample of a reading */
/* USER CODE END PV */
/* Private function prototypes -----------------------------------------------*/
static void MX_GPIO_Init(void);
static void MX_I2C2_Init(void);
static void MX_I2C4_Init(void);
void StartMPU6050Task(void *argument);
/* USER CODE BEGIN PFP */
static HAL_StatusTypeDef MPU6050_SelectAddress(void);
static HAL_StatusTypeDef MPU_WriteReg(
    uint8_t reg,
    uint8_t value
);
static HAL_StatusTypeDef MPU_ReadReg(
    uint8_t reg,
    uint8_t *value
);
static HAL_StatusTypeDef MPU6050_Init(void);
static HAL_StatusTypeDef MPU6050_ReadAccel(void);
static void Vibration_Reset(void);
static void Vibration_AddSample(int16_t x, int16_t y, int16_t z);
static HAL_StatusTypeDef INA219_ReadReg(
    uint8_t reg,
    uint16_t *value
);
static HAL_StatusTypeDef INA219_Init(void);
static HAL_StatusTypeDef INA219_ReadMeasurements(void);
static void I2C_Restart(I2C_HandleTypeDef *hi2c);
static void I2C4_FreeBus(void);
static uint8_t MPU_LostItsSettings(void);
static void WaitNextPeriod(uint32_t *nextTick, uint32_t period);
void StartINA219Task(void *argument);
static uint32_t IsFresh(uint32_t lastTick, uint32_t maxAge);
static void PublishSnapshot(void);
void StartPublishTask(void *argument);
static HAL_StatusTypeDef Temp_InitADC(void);
static float Temp_Filter(float celsius, uint8_t restart);
static uint32_t Temp_Read(uint8_t restart);
void StartTemperatureTask(void *argument);
void StartJoystickTask(void *argument);
/* USER CODE END PFP */
/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/*
 * Restart one I2C peripheral after an error.
 * Turning it off and on clears its internal state but keeps its
 * timing and pin configuration. The other I2C bus is not affected.
 */
static void I2C_Restart(I2C_HandleTypeDef *hi2c)
{
    __HAL_I2C_DISABLE(hi2c);
    /* The peripheral must stay off for at least 3 bus clock cycles */
    for (uint8_t i = 0; i < 4U; i++)
    {
        (void)hi2c->Instance->CR1;
    }
    __HAL_I2C_ENABLE(hi2c);
}
/* About 10 microseconds at 64 MHz */
static void ShortDelay(void)
{
    for (volatile uint32_t i = 0; i < 80U; i++)
    {
    }
}
/*
 * If a reading was interrupted (loose wire), the MPU can keep the data
 * line (SDA, PF15) low and block the bus. Up to 9 clock pulses on SCL
 * (PF14) make it finish and release the line.
 */
static void I2C4_FreeBus(void)
{
    if (HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_15) == GPIO_PIN_SET)
        return;                        /* the bus is free */
    MPU_BusStuck++;
    GPIO_InitTypeDef pin = {0};
    pin.Pin = GPIO_PIN_14 | GPIO_PIN_15;
    pin.Mode = GPIO_MODE_OUTPUT_OD;
    pin.Pull = GPIO_PULLUP;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14 | GPIO_PIN_15, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOF, &pin);
    for (uint8_t i = 0; i < 9U; i++)
    {
        if (HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_15) == GPIO_PIN_SET)
            break;
        HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_RESET);
        ShortDelay();
        HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET);
        ShortDelay();
    }
    /* STOP condition: SDA goes high while SCL is high */
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_RESET);
    ShortDelay();
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_15, GPIO_PIN_RESET);
    ShortDelay();
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET);
    ShortDelay();
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_15, GPIO_PIN_SET);
    ShortDelay();
    /* Give the pins back to I2C4, same settings as HAL_I2C_MspInit */
    pin.Mode = GPIO_MODE_AF_OD;
    pin.Alternate = GPIO_AF4_I2C4;
    HAL_GPIO_Init(GPIOF, &pin);
}
/* Sleep until the next period, without building up delay */
static void WaitNextPeriod(uint32_t *nextTick, uint32_t period)
{
    *nextTick += period;
    if ((int32_t)(*nextTick - osKernelGetTickCount()) > 0)
    {
        osDelayUntil(*nextTick);
    }
    else
    {
        /* We are late: start counting again from now */
        *nextTick = osKernelGetTickCount();
        osDelay(1);
    }
}
/* Find MPU6050 or MPU6500 */
static HAL_StatusTypeDef MPU6050_SelectAddress(void)
{
    const uint8_t addresses[2] =
    {
        MPU_ADDRESS_LOW,
        MPU_ADDRESS_HIGH
    };
    MPU_Address = 0;
    for (uint8_t i = 0; i < 2; i++)
    {
        if (HAL_I2C_IsDeviceReady(
                &hi2c4,
                (uint16_t)(addresses[i] << 1),
                3,
                100
            ) == HAL_OK)
        {
            MPU_Address = addresses[i];
            return HAL_OK;
        }
    }
    return HAL_ERROR;
}
/* MPU register write */
static HAL_StatusTypeDef MPU_WriteReg(
    uint8_t reg,
    uint8_t value
)
{
    return HAL_I2C_Mem_Write(
        &hi2c4,
        (uint16_t)(MPU_Address << 1),
        reg,
        I2C_MEMADD_SIZE_8BIT,
        &value,
        1,
        100
    );
}
/* MPU register read */
static HAL_StatusTypeDef MPU_ReadReg(
    uint8_t reg,
    uint8_t *value
)
{
    return HAL_I2C_Mem_Read(
        &hi2c4,
        (uint16_t)(MPU_Address << 1),
        reg,
        I2C_MEMADD_SIZE_8BIT,
        value,
        1,
        100
    );
}
/* Initialize MPU6050 / MPU6500 */
static HAL_StatusTypeDef MPU6050_Init(void)
{
    uint8_t id = 0;
    uint8_t tmp = 0;
    MPU_OK = 0;
    MPU_ID = 0;
    MPU_InitStage = 0;
    MPU_PWR1 = 0xFF;
    MPU_PWR2 = 0xFF;
    MPU_AccelCfg = 0xFF;
    MPU_AccelCfg2 = 0xFF;
    if (MPU6050_SelectAddress() != HAL_OK)
        return HAL_ERROR;
    MPU_InitStage = 1;
    /* Reset MPU */
    if (MPU_WriteReg(
            MPU_PWR_MGMT_1,
            0x80U
        ) != HAL_OK)
        return HAL_ERROR;
    MPU_InitStage = 2;
    osDelay(150);
    /* Identify sensor */
    if (MPU_ReadReg(
            MPU_WHO_AM_I,
            &id
        ) != HAL_OK)
        return HAL_ERROR;
    MPU_ID = id;
    if (id != 0x68U && id != 0x70U)
        return HAL_ERROR;
    MPU_InitStage = 3;
    /* Wake sensor */
    if (MPU_WriteReg(
            MPU_PWR_MGMT_1,
            0x01U
        ) != HAL_OK)
        return HAL_ERROR;
    osDelay(100);
    MPU_InitStage = 4;
    /* Enable accelerometer axes */
    if (MPU_WriteReg(
            MPU_PWR_MGMT_2,
            0x00U
        ) != HAL_OK)
        return HAL_ERROR;
    MPU_InitStage = 5;
    /* Accelerometer range +/-2g */
    if (MPU_WriteReg(
            MPU_ACCEL_CONFIG,
            0x00U
        ) != HAL_OK)
        return HAL_ERROR;
    MPU_InitStage = 6;
    /* Digital filtering */
    if (MPU_WriteReg(
            MPU_CONFIG,
            0x03U
        ) != HAL_OK)
        return HAL_ERROR;
    if (id == 0x70U)
    {
        if (MPU_WriteReg(
                MPU_ACCEL_CONFIG2,
                0x03U
            ) != HAL_OK)
            return HAL_ERROR;
    }
    MPU_InitStage = 7;
    /* Sample-rate divider */
    if (MPU_WriteReg(
            MPU_SMPLRT_DIV,
            MPU_SMPLRT_VALUE
        ) != HAL_OK)
        return HAL_ERROR;
    /* Verify sensor configuration */
    if (MPU_ReadReg(
            MPU_PWR_MGMT_1,
            &tmp
        ) != HAL_OK)
        return HAL_ERROR;
    MPU_PWR1 = tmp;
    if (MPU_ReadReg(
            MPU_PWR_MGMT_2,
            &tmp
        ) != HAL_OK)
        return HAL_ERROR;
    MPU_PWR2 = tmp;
    if (MPU_ReadReg(
            MPU_ACCEL_CONFIG,
            &tmp
        ) != HAL_OK)
        return HAL_ERROR;
    MPU_AccelCfg = tmp;
    if (id == 0x70U)
    {
        if (MPU_ReadReg(
                MPU_ACCEL_CONFIG2,
                &tmp
            ) != HAL_OK)
            return HAL_ERROR;
        MPU_AccelCfg2 = tmp;
    }
    MPU_InitStage = 8;
    if (MPU_PWR1 != 0x01U ||
        MPU_PWR2 != 0x00U ||
        MPU_AccelCfg != 0x00U)
    {
        return HAL_ERROR;
    }
    MPU_OK = 1;
    MPU_InitStage = 9;
    MPU_I2C_Error = 0;
    return HAL_OK;
}
/* Read acceleration */
static HAL_StatusTypeDef MPU6050_ReadAccel(void)
{
    uint8_t data[6];
    static uint8_t previous[6] = {0};
    static uint8_t havePrevious = 0;
    if (MPU_Address == 0U)
        return HAL_ERROR;
    if (HAL_I2C_Mem_Read(
            &hi2c4,
            (uint16_t)(MPU_Address << 1),
            MPU_ACCEL_XOUT_H,
            I2C_MEMADD_SIZE_8BIT,
            data,
            6,
            SENSOR_READ_TIMEOUT
        ) != HAL_OK)
    {
        return HAL_ERROR;
    }
    uint8_t changed = (havePrevious == 0U);
    for (uint8_t i = 0; i < 6; i++)
    {
        if (data[i] != previous[i])
            changed = 1U;
        previous[i] = data[i];
        MPU_Burst[i] = data[i];
    }
    havePrevious = 1;
    if (changed)
        MPU_ChangedSamples++;
    Accel_X_RAW =
        (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    Accel_Y_RAW =
        (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    Accel_Z_RAW =
        (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    Ax = Accel_X_RAW / MPU_COUNTS_PER_G;
    Ay = Accel_Y_RAW / MPU_COUNTS_PER_G;
    Az = Accel_Z_RAW / MPU_COUNTS_PER_G;
    MPU_Samples++;
    MPU_LastTick = osKernelGetTickCount();
    MPU_DataValid = 1;
    return HAL_OK;
}
/*
 * A loose power wire restarts the MPU, and it then forgets its settings
 * although it still answers. Returns 1 if that happened.
 */
static uint8_t MPU_LostItsSettings(void)
{
    uint8_t value = 0;
    if (MPU_ReadReg(MPU_SMPLRT_DIV, &value) != HAL_OK)
        return 0;                      /* handled by the next reading */
    return (value != MPU_SMPLRT_VALUE) ? 1U : 0U;
}
/*
 * Vibration level.
 * For each axis we keep the sum and the sum of squares of the raw samples.
 * At the end of the window: variance = mean(x^2) - mean(x)^2.
 * Subtracting the mean removes gravity, so a still sensor gives about 0.
 * Total level = sqrt(varianceX + varianceY + varianceZ).
 */
static int32_t vibSum[3];
static int64_t vibSumSquares[3];
static uint32_t vibCount;
/* Start a new window */
static void Vibration_ClearWindow(void)
{
    for (uint8_t axis = 0; axis < 3U; axis++)
    {
        vibSum[axis] = 0;
        vibSumSquares[axis] = 0;
    }
    vibCount = 0;
}
/* Sensor lost: drop the unfinished window and mark the level as invalid */
static void Vibration_Reset(void)
{
    Vibration_Valid = 0;
    Vibration_ClearWindow();
}
/* Add one sample, and calculate the level when the window is full */
static void Vibration_AddSample(int16_t x, int16_t y, int16_t z)
{
    const int16_t sample[3] = { x, y, z };
    for (uint8_t axis = 0; axis < 3U; axis++)
    {
        vibSum[axis] += sample[axis];
        vibSumSquares[axis] += (int32_t)sample[axis] * sample[axis];
    }
    vibCount++;
    if (vibCount < VIBRATION_WINDOW)
        return;
    /* Integer arithmetic keeps small vibrations exact next to 1 g gravity */
    int64_t total = 0;
    for (uint8_t axis = 0; axis < 3U; axis++)
    {
        total += (int64_t)VIBRATION_WINDOW * vibSumSquares[axis]
               - (int64_t)vibSum[axis] * vibSum[axis];
    }
    Vibration_RMS_g =
        sqrtf((float)total) / ((float)VIBRATION_WINDOW * MPU_COUNTS_PER_G);
    Vibration_Windows++;
    Vibration_Valid = 1;
    Vibration_ClearWindow();
}
/* INA219 16-bit register read */
static HAL_StatusTypeDef INA219_ReadReg(
    uint8_t reg,
    uint16_t *value
)
{
    uint8_t data[2] = {0};
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        &hi2c2,
        INA219_ADDRESS,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        2,
        100
    );
    if (status == HAL_OK)
        *value = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    return status;
}
/* Configure the INA219 and check that it accepted the configuration */
static HAL_StatusTypeDef INA219_Init(void)
{
    uint16_t config = 0;
    uint8_t data[2] =
    {
        (uint8_t)(INA219_CONFIG_VALUE >> 8),
        (uint8_t)(INA219_CONFIG_VALUE & 0xFFU)
    };
    ina219_status = 0;
    INA219_Config = 0;
    if (HAL_I2C_Mem_Write(
            &hi2c2,
            INA219_ADDRESS,
            INA219_REG_CONFIG,
            I2C_MEMADD_SIZE_8BIT,
            data,
            2,
            100
        ) != HAL_OK)
        return HAL_ERROR;
    if (INA219_ReadReg(INA219_REG_CONFIG, &config) != HAL_OK)
        return HAL_ERROR;
    INA219_Config = config;
    if (config != INA219_CONFIG_VALUE)
        return HAL_ERROR;
    ina219_status = 1;
    INA219_I2C_Error = 0;
    return HAL_OK;
}
/* Read shunt voltage and bus voltage */
static HAL_StatusTypeDef INA219_ReadMeasurements(void)
{
    uint16_t shuntReg = 0;
    uint16_t busReg = 0;
    if (INA219_ReadReg(INA219_REG_SHUNT, &shuntReg) != HAL_OK)
        return HAL_ERROR;
    if (INA219_ReadReg(INA219_REG_BUS, &busReg) != HAL_OK)
        return HAL_ERROR;
    /* Save raw registers */
    INA219_ShuntRaw = (int16_t)shuntReg;
    INA219_BusRaw = busReg;
    /* Bus-register diagnostic flags */
    INA219_ConversionReady = (uint8_t)((busReg >> 1) & 0x01U);
    INA219_Overflow = (uint8_t)(busReg & 0x01U);
    /* Shunt voltage: 1 step = 0.01 mV */
    INA219_Shunt_mV = (float)((int16_t)shuntReg) * 0.01f;
    /* Ohm's law: current = shunt voltage / shunt resistor (mV / ohm = mA) */
    INA219_Current_mA = INA219_Shunt_mV / INA219_SHUNT_OHM;
    /* Bus voltage: 1 step = 4 mV, value starts at bit 3 */
    INA219_Bus_V = (float)(busReg >> 3) * 0.004f;
    INA219_Samples++;
    INA219_LastTick = osKernelGetTickCount();
    INA219_MeasureOK = 1;
    return HAL_OK;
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
/* USER CODE BEGIN Boot_Mode_Sequence_1 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
    __HAL_RCC_HSEM_CLK_ENABLE();
    HAL_HSEM_ActivateNotification(
        __HAL_HSEM_SEMID_TO_MASK(HSEM_ID_0)
    );
    HAL_PWREx_ClearPendingEvent();
    HAL_PWREx_EnterSTOPMode(
        PWR_MAINREGULATOR_ON,
        PWR_STOPENTRY_WFE,
        PWR_D2_DOMAIN
    );
    __HAL_HSEM_CLEAR_FLAG(
        __HAL_HSEM_SEMID_TO_MASK(HSEM_ID_0)
    );
#endif
/* USER CODE END Boot_Mode_Sequence_1 */
  /* MCU Configuration--------------------------------------------------------*/
  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();
  /* USER CODE BEGIN Init */
  /* USER CODE END Init */
  /* USER CODE BEGIN SysInit */
    /*
     * Both cores configure pins on port B (OLED and LEDs on Cortex-M7,
     * INA219 on Cortex-M4). Let Cortex-M7 finish first so that the two
     * cores do not change the same registers at the same time.
     */
    HAL_Delay(CM7_GPIO_SETUP_MS);
  /* USER CODE END SysInit */
  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C2_Init();
  MX_I2C4_Init();
  /* USER CODE BEGIN 2 */
    HAL_Delay(100);
    /* Scan I2C4 */
    i2c_count = 0;
    scan_done = 0;
    for (uint8_t addr = 0x08;
         addr <= 0x77;
         addr++)
    {
        if (HAL_I2C_IsDeviceReady(
                &hi2c4,
                (uint16_t)(addr << 1),
                2,
                20
            ) == HAL_OK)
        {
            i2c_found[addr] = 1;
            i2c_count++;
        }
    }
    scan_done = 1;
    /* The INA219 is configured and read by INA219Task */
  /* USER CODE END 2 */
  /* Init scheduler */
  osKernelInitialize();
  /* USER CODE BEGIN RTOS_MUTEX */
  /* USER CODE END RTOS_MUTEX */
  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* USER CODE END RTOS_SEMAPHORES */
  /* USER CODE BEGIN RTOS_TIMERS */
  /* USER CODE END RTOS_TIMERS */
  /* USER CODE BEGIN RTOS_QUEUES */
  /* USER CODE END RTOS_QUEUES */
  /* Create the thread(s) */
  /* creation of MPU6050Task */
  MPU6050TaskHandle = osThreadNew(StartMPU6050Task, NULL, &MPU6050Task_attributes);
  /* USER CODE BEGIN RTOS_THREADS */
    if (MPU6050TaskHandle == NULL)
        Error_Handler();
    /* creation of INA219Task */
    INA219TaskHandle = osThreadNew(StartINA219Task, NULL, &INA219Task_attributes);
    if (INA219TaskHandle == NULL)
        Error_Handler();
    /* creation of PublishTask */
    PublishTaskHandle = osThreadNew(StartPublishTask, NULL, &PublishTask_attributes);
    if (PublishTaskHandle == NULL)
        Error_Handler();
    /* creation of TemperatureTask */
    TemperatureTaskHandle = osThreadNew(StartTemperatureTask, NULL, &TemperatureTask_attributes);
    if (TemperatureTaskHandle == NULL)
        Error_Handler();
    /* creation of JoystickTask */
    JoystickTaskHandle = osThreadNew(StartJoystickTask, NULL, &JoystickTask_attributes);
    if (JoystickTaskHandle == NULL)
        Error_Handler();
  /* USER CODE END RTOS_THREADS */
  /* USER CODE BEGIN RTOS_EVENTS */
  /* USER CODE END RTOS_EVENTS */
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
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{
  /* USER CODE BEGIN I2C2_Init 0 */
  /* USER CODE END I2C2_Init 0 */
  /* USER CODE BEGIN I2C2_Init 1 */
  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x10707DBC;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */
  /* USER CODE END I2C2_Init 2 */
}
/**
  * @brief I2C4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C4_Init(void)
{
  /* USER CODE BEGIN I2C4_Init 0 */
  /* USER CODE END I2C4_Init 0 */
  /* USER CODE BEGIN I2C4_Init 1 */
  /* USER CODE END I2C4_Init 1 */
  hi2c4.Instance = I2C4;
  hi2c4.Init.Timing = 0x10707DBC;
  hi2c4.Init.OwnAddress1 = 0;
  hi2c4.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c4.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c4.Init.OwnAddress2 = 0;
  hi2c4.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c4.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c4.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c4) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c4, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c4, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C4_Init 2 */
  /* The MPU sits on the motor: ignore noise pulses shorter than 125 ns
   * (8 clocks of 64 MHz) on its two wires */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c4, 8) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END I2C4_Init 2 */
}
/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */
  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}
/* USER CODE BEGIN 4 */
/**
 * Cortex-M4 current/voltage acquisition task (INA219, I2C2, 10 Hz).
 * Independent of the MPU6500: it uses its own bus and its own task.
 */
void StartINA219Task(void *argument)
{
    (void)argument;
    uint32_t period = osKernelGetTickFreq() / INA219_SAMPLE_RATE_HZ;
    for (;;)
    {
        /* Configure the INA219, and try again until it answers */
        if (INA219_Init() != HAL_OK)
        {
            INA219_MeasureOK = 0;
            INA219_Errors++;
            INA219_I2C_Error = HAL_I2C_GetError(&hi2c2);
            I2C_Restart(&hi2c2);
            osDelay(SENSOR_RETRY_MS);
            continue;
        }
        uint32_t nextTick = osKernelGetTickCount();
        uint8_t fails = 0;
        while (ina219_status)
        {
            WaitNextPeriod(&nextTick, period);
            if (INA219_ReadMeasurements() == HAL_OK)
            {
                fails = 0;
                continue;
            }
            fails++;
            INA219_Glitches++;
            INA219_I2C_Error = HAL_I2C_GetError(&hi2c2);
            I2C_Restart(&hi2c2);
            if (fails >= INA219_MAX_FAILS)
            {
                /* Mark the old values as invalid, then reconnect */
                INA219_MeasureOK = 0;
                ina219_status = 0;
                INA219_Errors++;
            }
        }
        osDelay(SENSOR_RETRY_MS);
    }
}
/* 1 if the last good reading is not older than maxAge (in ms) */
static uint32_t IsFresh(uint32_t lastTick, uint32_t maxAge)
{
    return ((osKernelGetTickCount() - lastTick) <= maxAge) ? 1U : 0U;
}
/*
 * Copy the latest readings into the shared memory.
 * "sequence" is odd during the copy and even when it is finished, so
 * Cortex-M7 can detect a half-written snapshot and read it again.
 */
static void PublishSnapshot(void)
{
    /* No sensor task may change the values during this short copy */
    taskENTER_CRITICAL();
    uint32_t mpuValid =
        (MPU_DataValid && IsFresh(MPU_LastTick, MPU_MAX_AGE_MS)) ? 1U : 0U;
    uint32_t inaValid =
        (INA219_MeasureOK && IsFresh(INA219_LastTick, INA219_MAX_AGE_MS)) ? 1U : 0U;
    Publish_Count++;
    SHARED_AREA->sequence++;
    __DMB();
    SHARED_AREA->data.layoutId = SHARED_LAYOUT_ID;
    SHARED_AREA->data.number = Publish_Count;
    SHARED_AREA->data.mpuValid = mpuValid;
    SHARED_AREA->data.vibrationValid = (mpuValid && Vibration_Valid) ? 1U : 0U;
    SHARED_AREA->data.inaValid = inaValid;
    SHARED_AREA->data.vibration_g = Vibration_RMS_g;
    SHARED_AREA->data.busVoltage_V = INA219_Bus_V;
    SHARED_AREA->data.current_mA = INA219_Current_mA;
    SHARED_AREA->data.mpuErrors = MPU_Errors;
    SHARED_AREA->data.inaErrors = INA219_Errors;
    SHARED_AREA->data.mpuGlitches = MPU_Glitches;
    SHARED_AREA->data.mpuPowerLosses = MPU_PowerLosses;
    SHARED_AREA->data.mpuBusStuck = MPU_BusStuck;
    SHARED_AREA->data.inaGlitches = INA219_Glitches;
    SHARED_AREA->data.stackFreeMpu = StackFree_MPU;
    SHARED_AREA->data.stackFreeIna = StackFree_INA;
    SHARED_AREA->data.stackFreePublish = StackFree_Publish;
    SHARED_AREA->data.tempValid =
        (Temp_Valid && IsFresh(Temp_LastTick, TEMP_MAX_AGE_MS)) ? 1U : 0U;
    SHARED_AREA->data.temperature_C = Temperature_C;
    SHARED_AREA->data.tempProblem = Temp_Problem;
    SHARED_AREA->data.tempErrors = Temp_Errors;
    SHARED_AREA->data.stackFreeTemp = StackFree_Temp;
    SHARED_AREA->data.joyValid = (Joy_Y.problem == JOY_OK) ? 1U : 0U;
    SHARED_AREA->data.joyPosition = Joy_Y.position;
    SHARED_AREA->data.joyPresses = Joy_Presses;
    SHARED_AREA->data.stackFreeJoy = StackFree_Joy;
    SHARED_AREA->data.joyProblem = Joy_Y.problem;
    SHARED_AREA->data.joyMillivolts = Joy_Y.millivolts;
    SHARED_AREA->data.joyXProblem = Joy_X.problem;
    SHARED_AREA->data.joyXPosition = Joy_X.position;
    SHARED_AREA->data.joyXMillivolts = Joy_X.millivolts;
    SHARED_AREA->data.joySwitch = Joy_Switch;
    SHARED_AREA->data.joyReference_mV = Joy_Reference_mV;
    __DMB();
    SHARED_AREA->sequence++;
    taskEXIT_CRITICAL();
}
/**
 * Cortex-M4 publish task (10 Hz).
 * It keeps running when a sensor fails, so Cortex-M7 can tell the
 * difference between "sensor lost" and "Cortex-M4 stopped".
 */
void StartPublishTask(void *argument)
{
    (void)argument;
    uint32_t period = osKernelGetTickFreq() / PUBLISH_RATE_HZ;
    uint32_t nextTick = osKernelGetTickCount();
    for (;;)
    {
        /* Measure the free stack once per second */
        if ((Publish_Count % PUBLISH_RATE_HZ) == 0U)
        {
            StackFree_MPU = osThreadGetStackSpace(MPU6050TaskHandle);
            StackFree_INA = osThreadGetStackSpace(INA219TaskHandle);
            StackFree_Publish = osThreadGetStackSpace(PublishTaskHandle);
            StackFree_Temp = osThreadGetStackSpace(TemperatureTaskHandle);
            StackFree_Joy = osThreadGetStackSpace(JoystickTaskHandle);
        }
        PublishSnapshot();
        WaitNextPeriod(&nextTick, period);
    }
}
/* -------------------------- Temperature sensor -------------------------- */
/*
 * ADC1 is used directly through its registers, because the project does not
 * contain the HAL ADC driver. Only Cortex-M4 uses ADC1 and pin PA3.
 */
/* Wait until a register bit is set or cleared. Gives up after 20 ms. */
static HAL_StatusTypeDef Temp_WaitBit(volatile uint32_t *reg, uint32_t bit, uint8_t set)
{
    uint32_t start = osKernelGetTickCount();
    while (((*reg & bit) != 0U) != (set != 0U))
    {
        if ((osKernelGetTickCount() - start) > 20U)
            return HAL_TIMEOUT;
    }
    return HAL_OK;
}
/* Start the converter: power on, calibrate, select channel 15, enable */
static HAL_StatusTypeDef Temp_InitADC(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_ADC12_CLK_ENABLE();
    __HAL_RCC_ADC12_FORCE_RESET();
    __HAL_RCC_ADC12_RELEASE_RESET();
    MODIFY_REG(GPIOA->PUPDR, 3UL << (TEMP_PIN_NUMBER * 2U), 0U);
    SET_BIT(GPIOA->MODER, 3UL << (TEMP_PIN_NUMBER * 2U));    /* analog */
    /* ADC clock = bus clock / 4 = 16 MHz */
    MODIFY_REG(ADC12_COMMON->CCR, ADC_CCR_CKMODE, ADC_CCR_CKMODE_1 | ADC_CCR_CKMODE_0);
    CLEAR_BIT(ADC1->CR, ADC_CR_DEEPPWD);
    SET_BIT(ADC1->CR, ADC_CR_ADVREGEN);
    osDelay(2);                              /* regulator start-up time */
    /* Newer chips divide the clock by 2 (8 MHz) and need boost level 1 */
    if (HAL_GetREVID() > REV_ID_Y)
        MODIFY_REG(ADC1->CR, ADC_CR_BOOST, ADC_CR_BOOST_0);
    CLEAR_BIT(ADC1->CR, ADC_CR_ADCALDIF);
    SET_BIT(ADC1->CR, ADC_CR_ADCAL);
    if (Temp_WaitBit(&ADC1->CR, ADC_CR_ADCAL, 0) != HAL_OK)
        return HAL_TIMEOUT;
    ShortDelay();
    /* One conversion per start, 16 bits, longest sampling time */
    SET_BIT(ADC1->CFGR, ADC_CFGR_OVRMOD);
    SET_BIT(ADC1->PCSEL, 1UL << TEMP_ADC_CHANNEL);
    SET_BIT(ADC1->SMPR2, ADC_SMPR2_SMP15);
    ADC1->SQR1 = TEMP_ADC_CHANNEL << ADC_SQR1_SQ1_Pos;
    ADC1->ISR = ADC_ISR_ADRDY;
    SET_BIT(ADC1->CR, ADC_CR_ADEN);
    return Temp_WaitBit(&ADC1->ISR, ADC_ISR_ADRDY, 1);
}
/* One conversion, about 0.1 ms */
static HAL_StatusTypeDef Temp_Convert(uint32_t *value)
{
    /* Write 1 only to ADSTART, not again to the other command bits */
    MODIFY_REG(ADC1->CR,
               ADC_CR_ADCAL | ADC_CR_JADSTP | ADC_CR_ADSTP | ADC_CR_JADSTART |
               ADC_CR_ADSTART | ADC_CR_ADDIS | ADC_CR_ADEN,
               ADC_CR_ADSTART);
    if (Temp_WaitBit(&ADC1->ISR, ADC_ISR_EOC, 1) != HAL_OK)
        return HAL_TIMEOUT;
    *value = ADC1->DR;                       /* reading DR clears EOC */
    return HAL_OK;
}
/*
 * Pull the pin weakly up (1) or down (2) for a moment, release it, then
 * measure once. With a sensor the pin returns to the sensor voltage.
 * With nothing connected it stays where it was pulled.
 * This only checks the wire. The value is not used for the temperature.
 */
static HAL_StatusTypeDef Temp_PullAndMeasure(uint32_t pull, uint32_t *value)
{
    uint32_t shift = TEMP_PIN_NUMBER * 2U;
    MODIFY_REG(GPIOA->PUPDR, 3UL << shift, pull << shift);
    MODIFY_REG(GPIOA->MODER, 3UL << shift, 0U);              /* input */
    ShortDelay();
    ShortDelay();
    SET_BIT(GPIOA->MODER, 3UL << shift);                     /* analog */
    MODIFY_REG(GPIOA->PUPDR, 3UL << shift, 0U);
    osDelay(TEMP_SETTLE_MS);                 /* let the LM35 recover */
    return Temp_Convert(value);
}
/*
 * Remove what a motor cannot do: jump. First take the middle one of the last
 * 5 readings, so one wrong reading has no effect. Then follow it slowly.
 */
static float Temp_Filter(float celsius, uint8_t restart)
{
    static float history[TEMP_HISTORY];
    static float smooth = 0.0f;
    static uint32_t next = 0;
    if (restart)
    {
        for (uint32_t i = 0; i < TEMP_HISTORY; i++)
            history[i] = celsius;
        smooth = celsius;
    }
    history[next] = celsius;
    next = (next + 1U) % TEMP_HISTORY;
    float sorted[TEMP_HISTORY];
    for (uint32_t i = 0; i < TEMP_HISTORY; i++)
    {
        uint32_t k = i;
        while (k > 0U && sorted[k - 1U] > history[i])
        {
            sorted[k] = sorted[k - 1U];
            k--;
        }
        sorted[k] = history[i];
    }
    smooth += (sorted[TEMP_HISTORY / 2U] - smooth) * TEMP_SMOOTH;
    return smooth;
}
/* One temperature reading. Returns TEMP_OK or the problem that was found. */
static uint32_t Temp_Read(uint8_t restart)
{
    uint32_t high = 0, low = 0, value = 0, sum = 0;
    uint32_t smallest = 0xFFFFFFFFUL, largest = 0;
    if (Temp_PullAndMeasure(1U, &high) != HAL_OK ||
        Temp_PullAndMeasure(2U, &low) != HAL_OK)
        return TEMP_ADC_ERROR;
    /* More than 10 % difference: the pin is not connected to anything */
    if (high > low + 6553U)
        return TEMP_NOT_CONNECTED;
    /* Now the real measurement, without pulling the pin */
    osDelay(TEMP_RECOVER_MS);
    uint32_t tick = osKernelGetTickCount();
    for (uint32_t i = 0; i < TEMP_SAMPLES; i++)
    {
        if (Temp_Convert(&value) != HAL_OK)
            return TEMP_ADC_ERROR;
        sum += value;
        if (value < smallest)
            smallest = value;
        if (value > largest)
            largest = value;
        tick++;
        osDelayUntil(tick);                  /* exactly 1 ms per sample */
    }
    Temp_Raw = sum / TEMP_SAMPLES;
    Temp_Noise_C = (float)(largest - smallest) * TEMP_ADC_SUPPLY_V /
                   TEMP_FULL_SCALE / TEMP_V_PER_DEGREE;
    float volt = (float)Temp_Raw * TEMP_ADC_SUPPLY_V / TEMP_FULL_SCALE;
    if (volt < TEMP_MIN_V)
        return TEMP_NO_SIGNAL;
    if (volt > TEMP_MAX_V)
        return TEMP_TOO_HIGH;
    Temperature_C = Temp_Filter(volt / TEMP_V_PER_DEGREE, restart);
    return TEMP_OK;
}
/**
 * Cortex-M4 temperature task (LM35 on A0, 2 Hz).
 */
void StartTemperatureTask(void *argument)
{
    (void)argument;
    uint8_t ready = 0;
    uint8_t fails = TEMP_MAX_FAILS;
    uint32_t nextTick = osKernelGetTickCount();
    for (;;)
    {
        if (!ready)
            ready = (Temp_InitADC() == HAL_OK) ? 1U : 0U;
        uint32_t problem = ready ? Temp_Read(Temp_Valid ? 0U : 1U) : TEMP_ADC_ERROR;
        if (problem == TEMP_ADC_ERROR)
            ready = 0;                       /* start the converter again */
        if (problem == TEMP_OK)
        {
            fails = 0;
            Temp_LastTick = osKernelGetTickCount();
            Temp_Valid = 1;
            Temp_Problem = TEMP_OK;
        }
        else if (fails < TEMP_MAX_FAILS)
        {
            fails++;
            if (fails == TEMP_MAX_FAILS)
            {
                Temp_Valid = 0;
                Temp_Problem = problem;
                Temp_Errors++;
            }
        }
        else
            Temp_Problem = problem;
        WaitNextPeriod(&nextTick, TEMP_PERIOD_MS);
    }
}
/* ------------------------------- Joystick -------------------------------- */
/*
 * The joystick has its own converter (ADC3), so it never disturbs the
 * temperature measurement on ADC1. Same start as in Temp_InitADC().
 */
static HAL_StatusTypeDef Joy_InitADC(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_ADC3_CLK_ENABLE();
    __HAL_RCC_ADC3_FORCE_RESET();
    __HAL_RCC_ADC3_RELEASE_RESET();
    /* ADC clock = bus clock / 4 = 16 MHz */
    MODIFY_REG(ADC3_COMMON->CCR, ADC_CCR_CKMODE, ADC_CCR_CKMODE_1 | ADC_CCR_CKMODE_0);
    CLEAR_BIT(ADC3->CR, ADC_CR_DEEPPWD);
    SET_BIT(ADC3->CR, ADC_CR_ADVREGEN);
    osDelay(2);                              /* regulator start-up time */
    if (HAL_GetREVID() > REV_ID_Y)
        MODIFY_REG(ADC3->CR, ADC_CR_BOOST, ADC_CR_BOOST_0);
    CLEAR_BIT(ADC3->CR, ADC_CR_ADCALDIF);
    SET_BIT(ADC3->CR, ADC_CR_ADCAL);
    if (Temp_WaitBit(&ADC3->CR, ADC_CR_ADCAL, 0) != HAL_OK)
        return HAL_TIMEOUT;
    ShortDelay();
    SET_BIT(ADC3->CFGR, ADC_CFGR_OVRMOD);
    __HAL_RCC_SYSCFG_CLK_ENABLE();           /* for the switch of pin A2 */
    SET_BIT(ADC3->PCSEL, (1UL << JOY_Y_CHANNEL) | (1UL << JOY_X_CHANNEL) |
                         (1UL << JOY_REF_CHANNEL));
    SET_BIT(ADC3->SMPR1, ADC_SMPR1_SMP1);
    SET_BIT(ADC3->SMPR2, ADC_SMPR2_SMP10 | ADC_SMPR2_SMP19);
    SET_BIT(ADC3_COMMON->CCR, ADC_CCR_VREFEN);
    ADC3->ISR = ADC_ISR_ADRDY;
    SET_BIT(ADC3->CR, ADC_CR_ADEN);
    return Temp_WaitBit(&ADC3->ISR, ADC_ISR_ADRDY, 1);
}
/* One conversion of one channel, about 0.1 ms */
static HAL_StatusTypeDef Joy_Convert(uint32_t channel, uint32_t *value)
{
    ADC3->SQR1 = channel << ADC_SQR1_SQ1_Pos;
    ADC3->ISR = ADC_ISR_EOC;                 /* forget an old result */
    /* Write 1 only to ADSTART, not again to the other command bits */
    MODIFY_REG(ADC3->CR,
               ADC_CR_ADCAL | ADC_CR_JADSTP | ADC_CR_ADSTP | ADC_CR_JADSTART |
               ADC_CR_ADSTART | ADC_CR_ADDIS | ADC_CR_ADEN,
               ADC_CR_ADSTART);
    if (Temp_WaitBit(&ADC3->ISR, ADC_ISR_EOC, 1) != HAL_OK)
        return HAL_TIMEOUT;
    *value = ADC3->DR;                       /* reading DR clears EOC */
    return HAL_OK;
}
/* Average of 8 conversions: the electrical noise of the motor disappears */
static HAL_StatusTypeDef Joy_ConvertAverage(uint32_t channel, uint32_t *value)
{
    uint32_t sum = 0, one = 0;
    for (uint32_t i = 0; i < JOY_AVERAGE; i++)
    {
        if (Joy_Convert(channel, &one) != HAL_OK)
            return HAL_TIMEOUT;
        sum += one;
    }
    *value = (sum + JOY_AVERAGE / 2U) / JOY_AVERAGE;
    return HAL_OK;
}
/*
 * Pull the pin weakly up (1) or down (2), release it, then measure. With a
 * joystick the pin returns at once to its voltage. With a loose wire it stays
 * where it was pulled, so the two results are very different.
 */
static HAL_StatusTypeDef Joy_PullAndMeasure(const volatile JoyAxis_t *axis,
                                            uint32_t pull, uint32_t *value)
{
    uint32_t shift = axis->pin * 2U;
    /* Pin PC3_C (A2) reaches the normal pin PC3 through a switch inside the
     * chip: closed for the pull test, open again for the measurement. */
    CLEAR_BIT(SYSCFG->PMCR, SYSCFG_PMCR_PC3SO);
    MODIFY_REG(GPIOC->PUPDR, 3UL << shift, pull << shift);
    MODIFY_REG(GPIOC->MODER, 3UL << shift, 0U);              /* input */
    ShortDelay();
    ShortDelay();
    SET_BIT(GPIOC->MODER, 3UL << shift);                     /* analog */
    MODIFY_REG(GPIOC->PUPDR, 3UL << shift, 0U);
    SET_BIT(SYSCFG->PMCR, SYSCFG_PMCR_PC3SO);
    ShortDelay();
    return Joy_Convert(axis->channel, value);
}
/* Finds the middle of this joystick. Returns the problem number. */
static uint32_t Joy_FindMiddle(volatile JoyAxis_t *axis, uint32_t value)
{
    if (value < JOY_MIDDLE_LOW || value > JOY_MIDDLE_HIGH)
    {
        axis->count = 0;
        return (value < JOY_MIDDLE_LOW) ? JOY_TOO_LOW : JOY_TOO_HIGH;
    }
    if (axis->count == 0U || value > axis->first + JOY_MIDDLE_STEADY ||
        value + JOY_MIDDLE_STEADY < axis->first)
    {
        axis->first = value;                 /* it moved: begin again */
        axis->sum = 0;
        axis->count = 0;
    }
    axis->sum += value;
    axis->count++;
    if (axis->count < JOY_MIDDLE_SAMPLES)
        return JOY_MEASURING_MIDDLE;
    axis->count = 0;
    axis->middle = axis->sum / JOY_MIDDLE_SAMPLES;
    return JOY_OK;
}
/* Position from the measured middle: -1000 ... +1000 */
static int32_t Joy_ToPosition(uint32_t value, uint32_t middle)
{
    int32_t position;
    if (value >= middle)
        position = (int32_t)((value - middle) * 1000U / (JOY_FULL_SCALE - middle));
    else
        position = -(int32_t)((middle - value) * 1000U / middle);
    return (position > -JOY_DEAD_ZONE && position < JOY_DEAD_ZONE) ? 0 : position;
}
/* One complete reading of one direction. Returns the problem number. */
static uint32_t Joy_Read(volatile JoyAxis_t *axis)
{
    uint32_t up = 0, down = 0, value = 0;
    if (Joy_PullAndMeasure(axis, 1U, &up) != HAL_OK ||
        Joy_PullAndMeasure(axis, 2U, &down) != HAL_OK ||
        Joy_ConvertAverage(axis->channel, &value) != HAL_OK)
        return JOY_ADC_ERROR;
    axis->millivolts = value * JOY_SUPPLY_MV / JOY_FULL_SCALE;
    if (((up > down) ? (up - down) : (down - up)) >= JOY_MAX_DIFFERENCE)
        return JOY_NOT_CONNECTED;
    if (axis->middle == 0U)
    {
        uint32_t problem = Joy_FindMiddle(axis, value);
        if (problem != JOY_OK)
            return problem;
    }
    axis->position = Joy_ToPosition(value, axis->middle);
    return JOY_OK;
}
static void Joy_Update(volatile JoyAxis_t *axis)
{
    uint32_t problem = Joy_Read(axis);
    if (problem != JOY_OK)
    {
        axis->position = 0;
        if (problem != JOY_MEASURING_MIDDLE)
            axis->count = 0;
        axis->middle = 0;                    /* measure the middle again */
    }
    axis->problem = problem;
}
void StartJoystickTask(void *argument)
{
    (void)argument;
    /* Cortex-M7 prepares other pins of port C during its start */
    osDelay(1000);
    /* Switch SW on A3 (PB1): input with pull-up, pressed = 0 */
    GPIO_InitTypeDef joySwitch = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    joySwitch.Pin = GPIO_PIN_1;
    joySwitch.Mode = GPIO_MODE_INPUT;
    joySwitch.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &joySwitch);
    while (Joy_InitADC() != HAL_OK)
    {
        Joy_Y.problem = JOY_ADC_ERROR;
        Joy_X.problem = JOY_ADC_ERROR;
        osDelay(1000);                       /* try again */
    }
    /* Test of the converter without any wire: measure the inside reference */
    uint32_t reference = 0;
    osDelay(2);
    if (Joy_ConvertAverage(JOY_REF_CHANNEL, &reference) == HAL_OK)
        Joy_Reference_mV = reference * JOY_SUPPLY_MV / JOY_FULL_SCALE;
    uint32_t downSamples = 0;
    uint32_t nextTick = osKernelGetTickCount();
    for (;;)
    {
        Joy_Update(&Joy_Y);
        Joy_Update(&Joy_X);
        /* Pressing the stick connects SW to GND */
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_RESET)
        {
            if (downSamples < JOY_PRESS_SAMPLES && ++downSamples == JOY_PRESS_SAMPLES)
            {
                Joy_Presses++;
                Joy_Switch = 1;
            }
        }
        else
        {
            downSamples = 0;
            Joy_Switch = 0;
        }
        WaitNextPeriod(&nextTick, JOY_PERIOD_MS);
    }
}
/* USER CODE END 4 */
/* USER CODE BEGIN Header_StartMPU6050Task */
/**
 * Cortex-M4 vibration acquisition task (MPU6500, I2C4, 100 Hz).
 * Higher priority than INA219Task because it has the shorter period.
 */
/* USER CODE END Header_StartMPU6050Task */
void StartMPU6050Task(void *argument)
{
  /* USER CODE BEGIN 5 */
    (void)argument;
    uint32_t period = osKernelGetTickFreq() / MPU_SAMPLE_RATE_HZ;
    osDelay(100);
    for (;;)
    {
        /* Configure the MPU, and try again until it answers */
        if (MPU6050_Init() != HAL_OK)
        {
            MPU_OK = 0;
            MPU_DataValid = 0;
            MPU_Errors++;
            MPU_I2C_Error = HAL_I2C_GetError(&hi2c4);
            I2C4_FreeBus();
            I2C_Restart(&hi2c4);
            osDelay(SENSOR_RETRY_MS);
            continue;
        }
        Vibration_Reset();
        uint32_t nextTick = osKernelGetTickCount();
        uint8_t fails = 0;
        while (MPU_OK)
        {
            if (MPU6050_ReadAccel() == HAL_OK)
            {
                fails = 0;
                Vibration_AddSample(Accel_X_RAW, Accel_Y_RAW, Accel_Z_RAW);
                /* Once per second: did the sensor restart by itself? */
                if ((MPU_Samples % MPU_SAMPLE_RATE_HZ) == 0U &&
                    MPU_LostItsSettings() && MPU_LostItsSettings())   /* twice: not noise */
                {
                    MPU_PowerLosses++;
                    fails = MPU_MAX_FAILS;
                }
            }
            else
            {
                /* One bad reading is tolerated: try again in 10 ms */
                fails++;
                MPU_Glitches++;
                MPU_I2C_Error = HAL_I2C_GetError(&hi2c4);
                I2C4_FreeBus();
                I2C_Restart(&hi2c4);
            }
            if (fails >= MPU_MAX_FAILS)
            {
                /* Mark the old values as invalid, then reconnect */
                MPU_OK = 0;
                MPU_DataValid = 0;
                Vibration_Reset();
                MPU_Errors++;
                break;
            }
            WaitNextPeriod(&nextTick, period);
        }
        osDelay(SENSOR_RETRY_MS);
    }
  /* USER CODE END 5 */
}
/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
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
    (void)file;
    (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
