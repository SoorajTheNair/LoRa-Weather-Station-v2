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
  *
  * Weather station sensor node (STM32L4 + SX1262)
  *   - BME280   : temperature / pressure / humidity (raw + calibration sent)
  *   - BH1750   : light (raw)
  *   - A3144    : anemometer hall sensor  -> wind speed      (from anemo.ino)
  *   - Reed     : tipping-bucket gauge    -> rainfall in mm  (from reed.ino)
  *   - pH probe : on ADC1 (replaces the old analog rain sensor) (from phSensor.ino)
  *
  * Adaptive transmission:
  *   Sensors are sampled every SAMPLE_PERIOD_MS. Normally a packet is sent
  *   every 30 s. If any reading changes by more than its threshold compared
  *   with the last transmitted packet, the node switches to FAST mode and
  *   sends every 10 s. It returns to 30 s after FAST_MODE_HOLD_MS with no
  *   further big change.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "sx126x.h"
#include "sx126x_hal.h"
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* ---- LoRa payload: copy this typedef VERBATIM to the gateway ---- */
#pragma pack(push, 1)
typedef struct {
    /* --- Measurements --- */
    int32_t  temp_raw;          /* BME280 raw temperature (gateway compensates)  */
    int32_t  press_raw;         /* BME280 raw pressure                           */
    int32_t  hum_raw;           /* BME280 raw humidity                           */
    uint16_t light_raw;         /* BH1750 raw count (lux = raw / 1.2)            */
    int16_t  ph_x100;           /* rainwater pH * 100       (e.g. 652 = 6.52)    */
    uint16_t wind_speed_x100;   /* average wind since last packet, m/s * 100     */
    uint32_t rain_mm_x100;      /* cumulative rainfall since boot, mm * 100      */

    /* --- BME280 calibration (unchanged) --- */
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
    uint8_t  dig_H1;
    int16_t  dig_H2;
    uint8_t  dig_H3;
    int16_t  dig_H4;
    int16_t  dig_H5;
    int8_t   dig_H6;

    /* --- Packet info --- */
    uint16_t seq;               /* packet counter                                */
    uint8_t  flags;             /* PKT_FLAG_* bits below                         */
} SensorPayload;                /* 58 bytes                                      */
#pragma pack(pop)

/* One full set of readings, in physical units, used for change detection */
typedef struct {
    /* raw values (go into the payload) */
    int32_t  temp_raw, press_raw, hum_raw;
    uint16_t light_raw;
    bool     bme_ok;
    bool     light_ok;

    /* physical values */
    float    temp_c;
    float    hum_pct;
    float    press_hpa;
    float    lux;
    float    ph;
    float    ph_volt;
    float    wind_mps;          /* wind over the last sample window */
    uint32_t rain_tips;         /* cumulative tips since boot       */
} Readings;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---------------- LoRa ---------------- */
#define LORA_FREQ_HZ        865000000UL
#define LORA_TX_POWER_DBM   22
#define LORA_SF             SX126X_LORA_SF9
#define LORA_BW             SX126X_LORA_BW_125
#define LORA_CR             SX126X_LORA_CR_4_7
#define LORA_PREAMBLE_LEN   8
#define LORA_SYNC_WORD      0x12        /* The semtech C driver expects uint8_t and translates it internally */

/* ---------------- I2C sensors ---------------- */
#define BME280_ADDR (0x76 << 1)
#define BH1750_ADDR (0x23 << 1)
#define CTRL_HUM 0xF2
#define CTRL_MEAS 0xF4
#define CONFIG 0xF5
#define PRESS_MSB 0xF7
#define I2C_TIMEOUT_MS      100U        /* was HAL_MAX_DELAY: a stuck bus would hang the node */

/* ---------------- Anemometer (from anemo.ino) ---------------- */
#define HALL_DEBOUNCE_MS    5U          /* level must be stable this long (same as anemo.ino) */
#define WIND_PULSES_PER_REV 1U          /* magnets on the rotor                               */
#define WIND_MPS_PER_HZ     0.667f      /* m/s per rev/s. 0.667 = 2.4 km/h per rev/s, the usual
                                           cup-anemometer figure. CALIBRATE for your rotor.  */

/* ---------------- Rain gauge (from reed.ino) ---------------- */
#define RAIN_MM_PER_TIP     0.16f        /* standard calibration: 0.2 mm per tip */
#define RAIN_TIP_LOCKOUT_MS 200U        /* one tip per 200 ms (same as reed.ino) */

/* ---------------- pH sensor (from phSensor.ino) ---------------- */
#define PH_SAMPLES          10
#define PH_SAMPLE_DELAY_MS  30
#define PH_ADC_VREF         3.3f        /* VDDA */
#define PH_ADC_MAX          4095.0f     /* 12-bit */
#define PH_DIVIDER_RATIO    1.0f        /* (R1+R2)/R2 if you add a divider; 1.0 = direct */
#define PH_SLOPE            (-5.70f)    /* from phSensor.ino */
#define PH_OFFSET           (21.34f + 0.05f) /* from phSensor.ino - re-check with buffers */

/* ---------------- Adaptive transmission ---------------- */
#define SAMPLE_PERIOD_MS        2000U   /* how often sensors are checked for change */
#define TX_INTERVAL_NORMAL_MS   30000U  /* normal interval                          */
#define TX_INTERVAL_FAST_MS     10000U  /* interval after a big change              */
#define FAST_MODE_HOLD_MS       60000U  /* stay fast this long after last big change */

/* "Massive change" thresholds, compared with the last transmitted packet */
#define CHG_TEMP_C          1.0f        /* deg C            */
#define CHG_HUM_PCT         5.0f        /* %RH              */
#define CHG_PRESS_HPA       1.0f        /* hPa              */
#define CHG_LUX_REL         0.50f       /* 50 % of previous */
#define CHG_LUX_ABS         500.0f      /* ...but at least 500 lux (avoids night-time noise) */
#define CHG_WIND_MPS        3.0f        /* m/s              */
#define CHG_PH              0.5f        /* pH units         */
#define CHG_RAIN_TIPS       1U          /* any new tip = rain started/continuing */

#define CHG_BIT_TEMP        (1u << 0)
#define CHG_BIT_HUM         (1u << 1)
#define CHG_BIT_PRESS       (1u << 2)
#define CHG_BIT_LIGHT       (1u << 3)
#define CHG_BIT_WIND        (1u << 4)
#define CHG_BIT_PH          (1u << 5)
#define CHG_BIT_RAIN        (1u << 6)

/* Payload flags */
#define PKT_FLAG_FAST_MODE    0x01      /* node is in 10 s mode (big change)     */
#define PKT_FLAG_BME_ERROR    0x02      /* BME280 read failed, raw values are 0  */
#define PKT_FLAG_LIGHT_ERROR  0x04      /* BH1750 read failed                    */
#define PKT_FLAG_FIRST_PKT    0x08      /* first packet after boot (rain total reset) */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint8_t dio1_fired = 0;

uint16_t dig_T1;
int16_t dig_T2, dig_T3;
uint16_t dig_P1;
int16_t dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
uint8_t dig_H1;
int16_t dig_H2;
uint8_t dig_H3;
int16_t dig_H4, dig_H5;
int8_t dig_H6;

int32_t t_fine;

SensorPayload payload;

/* Pulse counters, updated every 1 ms from the SysTick hook (HAL_IncTick).
 * Counting in the tick interrupt means no pulses are lost while the main
 * loop is blocked in LoRa TX / ACK wait (up to ~6 s). */
static volatile bool     pulse_inputs_ready = false;
static volatile uint32_t wind_pulse_count   = 0;
static volatile uint32_t rain_tip_count     = 0;

static volatile uint8_t  hall_raw;
static volatile uint8_t  hall_stable;
static volatile uint32_t hall_last_change_ms;
static volatile uint8_t  reed_prev;
static volatile uint32_t reed_last_tip_ms;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */
static void lora_init(void);
static void lora_transmit(const uint8_t* payload, uint8_t len);
static void lora_receive_ack(void);
static void uart_print(const char* msg);

void BME280_Init(void);
bool BME280_Read_Raw(int32_t*, int32_t*, int32_t*);
void BME280_Read_Calib(void);
static int32_t  BME280_Compensate_T(int32_t adc_T);
static uint32_t BME280_Compensate_P(int32_t adc_P);
static uint32_t BME280_Compensate_H(int32_t adc_H);
void BH1750_Init(void);
bool BH1750_Read_Raw(uint16_t *raw);
float PH_Read(float *voltage_out);

static void     Pulse_Inputs_Init(void);
static void     Pulse_Inputs_Poll_1ms(uint32_t now);
static float    Wind_Speed_From_Pulses(uint32_t pulses, uint32_t dt_ms);
static void     Sensors_ReadAll(Readings *r);
static uint32_t Detect_Big_Change(const Readings *now, const Readings *ref);
static void     Build_Payload(const Readings *r, float wind_avg_mps, uint16_t seq, uint8_t flags);
static void     Print_Readings(const Readings *r, float wind_avg_mps, uint16_t seq, bool fast);
static void     Print_Change(uint32_t mask);
static const char *fmt_fixed(char *out, size_t n, float v, uint8_t decimals);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static inline float absf(float x) { return (x < 0.0f) ? -x : x; }
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(500);
  uart_print("STM32 LoRa Transmitter starting...\r\n");
  lora_init();
  BME280_Init();
  BH1750_Init();
  Pulse_Inputs_Init();

  {
      char b[96];
      snprintf(b, sizeof(b), "Payload size: %u bytes | TX every %lu s, %lu s on big change\r\n",
               (unsigned)sizeof(SensorPayload),
               (unsigned long)(TX_INTERVAL_NORMAL_MS / 1000U),
               (unsigned long)(TX_INTERVAL_FAST_MS / 1000U));
      uart_print(b);
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  Readings r;
  Readings last_sent;
  memset(&last_sent, 0, sizeof(last_sent));

  uint16_t seq             = 0;
  bool     first_tx        = true;
  bool     fast_mode       = false;
  uint32_t last_tx_ms      = HAL_GetTick();
  uint32_t last_change_ms  = 0;
  uint32_t wind_pulses_at_tx = wind_pulse_count;

  while (1)
  {
    uint32_t sample_ms = HAL_GetTick();
    Sensors_ReadAll(&r);

    /* ---- 1. Has anything changed a lot since the last packet? ---- */
    uint32_t chg = first_tx ? 0 : Detect_Big_Change(&r, &last_sent);
    if (chg)
    {
        if (!fast_mode) uart_print("** Big change -> FAST mode (10 s) **\r\n");
        Print_Change(chg);
        fast_mode      = true;
        last_change_ms = sample_ms;
    }
    else if (fast_mode && (sample_ms - last_change_ms) >= FAST_MODE_HOLD_MS)
    {
        fast_mode = false;
        uart_print("** Conditions stable -> NORMAL mode (30 s) **\r\n");
    }

    /* ---- 2. Transmit if the current interval has elapsed ---- */
    uint32_t interval = fast_mode ? TX_INTERVAL_FAST_MS : TX_INTERVAL_NORMAL_MS;
    if (first_tx || (sample_ms - last_tx_ms) >= interval)
    {
        /* Average wind speed over the whole period since the last packet */
        uint32_t pulses_now = wind_pulse_count;
        float wind_avg = Wind_Speed_From_Pulses(pulses_now - wind_pulses_at_tx,
                                                sample_ms - last_tx_ms);

        uint8_t flags = 0;
        if (fast_mode)    flags |= PKT_FLAG_FAST_MODE;
        if (!r.bme_ok)    flags |= PKT_FLAG_BME_ERROR;
        if (!r.light_ok)  flags |= PKT_FLAG_LIGHT_ERROR;
        if (first_tx)     flags |= PKT_FLAG_FIRST_PKT;

        Build_Payload(&r, wind_avg, seq, flags);
        Print_Readings(&r, wind_avg, seq, fast_mode);

        lora_transmit((const uint8_t*)&payload, sizeof(SensorPayload));

        /* Wait for ACK from gateway */
        lora_receive_ack();

        last_sent         = r;          /* new baseline for change detection */
        last_tx_ms        = sample_ms;
        wind_pulses_at_tx = pulses_now;
        first_tx          = false;
        seq++;
    }

    /* ---- 3. Wait for the next sample slot ---- */
    while ((HAL_GetTick() - sample_ms) < SAMPLE_PERIOD_MS)
    {
        HAL_Delay(10);
    }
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

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 16;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */
  /* pH sensor now on this channel (old analog rain sensor removed).
   * 2.5 cycles is too short for a stable reading of the pH board's output,
   * so use the longest sampling time. Kept in a USER CODE block so CubeMX
   * regeneration does not undo it. */
  sConfig.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /* STM32L4 ADC must be calibrated once after power-up for accurate readings */
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END ADC1_Init 2 */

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
  hi2c1.Init.Timing = 0x00B07CB4;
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

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(NSS_GPIO_Port, NSS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RST_GPIO_Port, RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : NSS_Pin */
  GPIO_InitStruct.Pin = NSS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(NSS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : RST_Pin */
  GPIO_InitStruct.Pin = RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : BUSY_Pin HALL_Pin REED_Pin */
  GPIO_InitStruct.Pin = BUSY_Pin|HALL_Pin|REED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : DIO1_Pin */
  GPIO_InitStruct.Pin = DIO1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(DIO1_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
  /* Anemometer A3144 is open-collector -> needs a pull-up (anemo.ino: INPUT_PULLUP) */
  GPIO_InitStruct.Pin  = HALL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(HALL_GPIO_Port, &GPIO_InitStruct);

  /* Rain gauge wired 3.3V -> reed -> pin -> needs a pull-down (reed.ino: INPUT_PULLDOWN) */
  GPIO_InitStruct.Pin  = REED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(REED_GPIO_Port, &GPIO_InitStruct);
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == DIO1_Pin)
        dio1_fired = 1;
}

/* ===================================================================
 *  1 ms tick hook: HAL_IncTick() is a weak HAL function called from
 *  SysTick_Handler every millisecond. We keep its original job
 *  (advance uwTick) and also poll the hall + reed inputs here.
 * =================================================================== */
void HAL_IncTick(void)
{
    uwTick += (uint32_t)uwTickFreq;

    if (pulse_inputs_ready)
    {
        Pulse_Inputs_Poll_1ms(uwTick);
    }
}

static void Pulse_Inputs_Init(void)
{
    pulse_inputs_ready = false;

    uint32_t now = HAL_GetTick();

    hall_raw            = (HAL_GPIO_ReadPin(HALL_GPIO_Port, HALL_Pin) == GPIO_PIN_SET) ? 1u : 0u;
    hall_stable         = hall_raw;
    hall_last_change_ms = now;

    reed_prev           = (HAL_GPIO_ReadPin(REED_GPIO_Port, REED_Pin) == GPIO_PIN_SET) ? 1u : 0u;
    reed_last_tip_ms    = now;

    wind_pulse_count = 0;
    rain_tip_count   = 0;

    pulse_inputs_ready = true;
}

static void Pulse_Inputs_Poll_1ms(uint32_t now)
{
    /* ---------- Anemometer: port of anemo.ino ---------- */
    uint8_t reading = ((HALL_GPIO_Port->IDR & HALL_Pin) != 0u) ? 1u : 0u;

    /* Detect a possible state change */
    if (reading != hall_raw)
    {
        hall_raw            = reading;
        hall_last_change_ms = now;
    }

    /* Accept the transition only after it has been stable for HALL_DEBOUNCE_MS */
    if ((hall_raw != hall_stable) && ((now - hall_last_change_ms) >= HALL_DEBOUNCE_MS))
    {
        uint8_t previous = hall_stable;
        hall_stable = hall_raw;

        /* Count one activation: HIGH -> LOW (magnet arrives) */
        if (previous == 1u && hall_stable == 0u)
        {
            wind_pulse_count++;
        }
    }

    /* ---------- Rain gauge: port of reed.ino ---------- */
    uint8_t reed = ((REED_GPIO_Port->IDR & REED_Pin) != 0u) ? 1u : 0u;

    /* Rising edge (reed closes), count only one tip within the lockout period */
    if (reed && !reed_prev && ((now - reed_last_tip_ms) > RAIN_TIP_LOCKOUT_MS))
    {
        rain_tip_count++;
        reed_last_tip_ms = now;
    }
    reed_prev = reed;
}

static float Wind_Speed_From_Pulses(uint32_t pulses, uint32_t dt_ms)
{
    if (dt_ms == 0u) return 0.0f;
    float rev_per_s = ((float)pulses / (float)WIND_PULSES_PER_REV) * 1000.0f / (float)dt_ms;
    return rev_per_s * WIND_MPS_PER_HZ;
}

static void uart_print(const char* msg)
{
    HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
}

static void lora_init(void)
{
    uart_print("lora_init() started\r\n");
    char buf[64];

    /* 1. Hardware reset */
    sx126x_hal_reset(NULL);
    uart_print("Reset done\r\n");
    HAL_Delay(200);
    uart_print("Delay done\r\n");

    /* 2. Read initial chip status to verify SPI communication */
    sx126x_chip_status_t status = {0};
    sx126x_errors_mask_t errors = 0;

    sx126x_get_status(NULL, &status);
    snprintf(buf, sizeof(buf), "chip_mode=%d cmd_status=%d\r\n",
             status.chip_mode, status.cmd_status);
    uart_print(buf);

    sx126x_get_device_errors(NULL, &errors);
    snprintf(buf, sizeof(buf), "device_errors=0x%04X\r\n", errors);
    uart_print(buf);

    /* Clear any stale errors */
    sx126x_clear_device_errors(NULL);
    HAL_Delay(10);

    /* 3. Set standby mode (RC oscillator) */
    sx126x_set_standby(NULL, SX126X_STANDBY_CFG_RC);
    HAL_Delay(10);

    /* 3.5 FIX: Enable DIO3 as TCXO control
     * Most SX1262 modules have a TCXO that needs to be powered via DIO3.
     * Without this, the PLL will not lock and TX/RX commands will be rejected!
     * 1.7V is the standard voltage for most modules (e.g. Ebyte, Heltec).
     * The delay is 320 * 15.625us = 5ms */
    sx126x_set_dio3_as_tcxo_ctrl(NULL, SX126X_TCXO_CTRL_1_7V, 320);

    /* 3.6 FIX: Use DCDC instead of LDO for better efficiency */
    sx126x_set_reg_mode(NULL, SX126X_REG_MODE_DCDC);

    /* 4. FIX: Enable DIO2 as RF switch control
     * Most SX1262 modules use DIO2 to drive the TX/RX antenna switch.
     * Without this, the antenna path is never activated! */
    sx126x_set_dio2_as_rf_sw_ctrl(NULL, true);

    /* 5. Set packet type to LoRa */
    sx126x_set_pkt_type(NULL, SX126X_PKT_TYPE_LORA);

    /* 5.5 Boosted RX gain: ~3 dB better sensitivity for receiving the ACK */
    sx126x_cfg_rx_boosted(NULL, true);

    /* 6. FIX: Image calibration for 865 MHz ISM band (India)
     * Required for proper RF performance at the target frequency */
    sx126x_cal_img_in_mhz(NULL, 863, 870);
    HAL_Delay(10);

    /* 7. Set RF frequency */
    sx126x_set_rf_freq(NULL, LORA_FREQ_HZ);

    /* 8. PA configuration for SX1262 (high power variant) */
    sx126x_pa_cfg_params_t pa_cfg = {
        .pa_duty_cycle = 0x04,
        .hp_max        = 0x07,
        .device_sel    = 0x00,   /* 0x00 = SX1262 */
        .pa_lut        = 0x01
    };
    sx126x_set_pa_cfg(NULL, &pa_cfg);

    /* 9. FIX: TX clamp workaround (recommended by Semtech for SX1262) */
    sx126x_cfg_tx_clamp(NULL);

    /* 10. Set TX power and ramp time */
    sx126x_set_tx_params(NULL, LORA_TX_POWER_DBM, SX126X_RAMP_200_US);

    /* 11. Set LoRa modulation parameters — MUST match ESP8266 receiver */
    sx126x_mod_params_lora_t mod = {
        .sf   = LORA_SF,
        .bw   = LORA_BW,
        .cr   = LORA_CR,
        .ldro = 0
    };
    sx126x_set_lora_mod_params(NULL, &mod);

    /* 12. Set LoRa packet parameters */
    sx126x_pkt_params_lora_t pkt = {
        .preamble_len_in_symb = LORA_PREAMBLE_LEN,
        .header_type          = SX126X_LORA_PKT_EXPLICIT,
        .pld_len_in_bytes     = 64,
        .crc_is_on            = true,
        .invert_iq_is_on      = false
    };
    sx126x_set_lora_pkt_params(NULL, &pkt);

    /* 13. Set sync word (0x12 = private network, matches RadioLib default) */
    sx126x_set_lora_sync_word(NULL, LORA_SYNC_WORD);

    /* 14. FIX: Set buffer base addresses explicitly */
    sx126x_set_buffer_base_address(NULL, 0, 0);

    /* 15. Configure DIO1 IRQ for TX_DONE and TIMEOUT */
    sx126x_set_dio_irq_params(NULL,
        SX126X_IRQ_TX_DONE | SX126X_IRQ_TIMEOUT,
        SX126X_IRQ_TX_DONE | SX126X_IRQ_TIMEOUT,
        SX126X_IRQ_NONE,
        SX126X_IRQ_NONE);

    /* 16. Verify final chip status */
    sx126x_get_status(NULL, &status);
    snprintf(buf, sizeof(buf), "Final: chip_mode=%d CMD=%d\r\n",
             status.chip_mode, status.cmd_status);
    uart_print(buf);
    uart_print("LoRa init done\r\n");
}

static void lora_transmit(const uint8_t* payload_data, uint8_t len)
{
    uint8_t payload[255] = {0};
    memcpy(payload, payload_data, len);

    /* Update packet params with actual payload length */
    sx126x_pkt_params_lora_t pkt = {
        .preamble_len_in_symb = LORA_PREAMBLE_LEN,
        .header_type          = SX126X_LORA_PKT_EXPLICIT,
        .pld_len_in_bytes     = len,
        .crc_is_on            = true,
        .invert_iq_is_on      = false
    };
    sx126x_set_lora_pkt_params(NULL, &pkt);

    /* Write payload to TX buffer at offset 0 */
    sx126x_write_buffer(NULL, 0, payload, len);

    /* Clear all IRQ flags before TX */
    sx126x_clear_irq_status(NULL, SX126X_IRQ_ALL);
    dio1_fired = 0;

    /* Start transmission. The driver takes milliseconds; 0 = no timeout. */
    sx126x_set_tx(NULL, 0);

    /* Poll DIO1 for TX_DONE (more reliable than interrupt for debugging) */
    uint32_t t0 = HAL_GetTick();
    while (HAL_GPIO_ReadPin(DIO1_GPIO_Port, DIO1_Pin) == GPIO_PIN_RESET)
    {
        if ((HAL_GetTick() - t0) > 5000)
        {
            uart_print("TX timeout - DIO1 never went high\r\n");

            /* Print diagnostic info on timeout */
            char dbuf[64];
            sx126x_chip_status_t st = {0};
            sx126x_get_status(NULL, &st);
            snprintf(dbuf, sizeof(dbuf), "  chip_mode=%d cmd=%d\r\n",
                     st.chip_mode, st.cmd_status);
            uart_print(dbuf);

            sx126x_irq_mask_t irq_dbg = 0;
            sx126x_get_irq_status(NULL, &irq_dbg);
            snprintf(dbuf, sizeof(dbuf), "  irq_status=0x%04X\r\n", irq_dbg);
            uart_print(dbuf);
            return;
        }
    }

    /* No UART prints here, so the node switches to RX as fast as
     * possible and doesn't miss the gateway's ACK. */
    sx126x_irq_mask_t irq;
    sx126x_get_and_clear_irq_status(NULL, &irq);
}

static void lora_receive_ack(void)
{
    char abuf[64];

    uart_print("Waiting for ACK from gateway...\r\n");

    /* Reconfigure IRQ for RX_DONE and TIMEOUT */
    sx126x_set_dio_irq_params(NULL,
        SX126X_IRQ_RX_DONE | SX126X_IRQ_TIMEOUT | SX126X_IRQ_CRC_ERROR,
        SX126X_IRQ_RX_DONE | SX126X_IRQ_TIMEOUT | SX126X_IRQ_CRC_ERROR,
        SX126X_IRQ_NONE,
        SX126X_IRQ_NONE);

    /* Set packet params for receiving ACK (expect 3 bytes, but use explicit header) */
    sx126x_pkt_params_lora_t pkt = {
        .preamble_len_in_symb = LORA_PREAMBLE_LEN,
        .header_type          = SX126X_LORA_PKT_EXPLICIT,
        .pld_len_in_bytes     = 3,
        .crc_is_on            = true,
        .invert_iq_is_on      = false
    };
    sx126x_set_lora_pkt_params(NULL, &pkt);

    /* Set buffer base address for RX */
    sx126x_set_buffer_base_address(NULL, 0, 0);

    /* Clear all IRQ flags */
    sx126x_clear_irq_status(NULL, SX126X_IRQ_ALL);
    dio1_fired = 0;

    /* sx126x_set_rx() takes MILLISECONDS (max 262143 ms). */
    sx126x_status_t rs = sx126x_set_rx(NULL, 5000);
    if (rs != SX126X_STATUS_OK)
    {
        snprintf(abuf, sizeof(abuf), "set_rx failed: %d\r\n", rs);
        uart_print(abuf);
    }

    /* Poll DIO1 for RX_DONE or TIMEOUT */
    uint32_t t0 = HAL_GetTick();
    while (HAL_GPIO_ReadPin(DIO1_GPIO_Port, DIO1_Pin) == GPIO_PIN_RESET)
    {
        if ((HAL_GetTick() - t0) > 6000)  /* Safety timeout slightly longer than radio timeout */
        {
            uart_print("ACK: MCU timeout waiting for DIO1\r\n");
            /* Force back to standby */
            sx126x_set_standby(NULL, SX126X_STANDBY_CFG_RC);
            goto restore_tx;
        }
    }

    /* Read IRQ status */
    sx126x_irq_mask_t irq = 0;
    sx126x_get_and_clear_irq_status(NULL, &irq);

    snprintf(abuf, sizeof(abuf), "ACK IRQ flags: 0x%04X\r\n", irq);
    uart_print(abuf);

    if (irq & SX126X_IRQ_RX_DONE)
    {
        /* Read the received data */
        sx126x_rx_buffer_status_t rx_status;
        sx126x_get_rx_buffer_status(NULL, &rx_status);

        uint8_t ack_buf[8] = {0};
        uint8_t rx_len = rx_status.pld_len_in_bytes;
        if (rx_len > sizeof(ack_buf)) rx_len = sizeof(ack_buf);

        sx126x_read_buffer(NULL, rx_status.buffer_start_pointer, ack_buf, rx_len);

        if (rx_len == 3 && ack_buf[0] == 'A' && ack_buf[1] == 'C' && ack_buf[2] == 'K')
        {
            uart_print(">>> ACK RECEIVED from gateway! <<<\r\n");
        }
        else
        {
            snprintf(abuf, sizeof(abuf), "ACK: Unexpected data (%d bytes)\r\n", rx_len);
            uart_print(abuf);
        }

        if (irq & SX126X_IRQ_CRC_ERROR)
        {
            uart_print("ACK: CRC error on received packet\r\n");
        }
    }
    else if (irq & SX126X_IRQ_TIMEOUT)
    {
        uart_print("ACK: RX timeout - no ACK received\r\n");
    }
    else
    {
        uart_print("ACK: Unknown IRQ state\r\n");
    }

restore_tx:
    /* Restore TX IRQ configuration for next transmission */
    sx126x_set_dio_irq_params(NULL,
        SX126X_IRQ_TX_DONE | SX126X_IRQ_TIMEOUT,
        SX126X_IRQ_TX_DONE | SX126X_IRQ_TIMEOUT,
        SX126X_IRQ_NONE,
        SX126X_IRQ_NONE);
}

// ================= SENSOR FUNCTIONS =================
void BME280_Read_Calib(void)
{
    uint8_t calib[26];
    if (HAL_I2C_Mem_Read(&hi2c1, BME280_ADDR, 0x88, 1, calib, 26, I2C_TIMEOUT_MS) != HAL_OK)
    {
        uart_print("BME280: calibration read FAILED\r\n");
        return;
    }

    dig_T1 = (calib[1]<<8) | calib[0];
    dig_T2 = (calib[3]<<8) | calib[2];
    dig_T3 = (calib[5]<<8) | calib[4];

    dig_P1 = (calib[7]<<8) | calib[6];
    dig_P2 = (calib[9]<<8) | calib[8];
    dig_P3 = (calib[11]<<8) | calib[10];
    dig_P4 = (calib[13]<<8) | calib[12];
    dig_P5 = (calib[15]<<8) | calib[14];
    dig_P6 = (calib[17]<<8) | calib[16];
    dig_P7 = (calib[19]<<8) | calib[18];
    dig_P8 = (calib[21]<<8) | calib[20];
    dig_P9 = (calib[23]<<8) | calib[22];

    dig_H1 = calib[25];

    uint8_t hcalib[7];
    if (HAL_I2C_Mem_Read(&hi2c1, BME280_ADDR, 0xE1, 1, hcalib, 7, I2C_TIMEOUT_MS) != HAL_OK)
    {
        uart_print("BME280: humidity calibration read FAILED\r\n");
        return;
    }

    dig_H2 = (hcalib[1]<<8) | hcalib[0];
    dig_H3 = hcalib[2];
    /* E4 / E6 are signed bytes per the Bosch datasheet */
    dig_H4 = (int16_t)(((int16_t)(int8_t)hcalib[3] * 16) | (hcalib[4] & 0x0F));
    dig_H5 = (int16_t)(((int16_t)(int8_t)hcalib[5] * 16) | (hcalib[4] >> 4));
    dig_H6 = (int8_t)hcalib[6];
}

void BH1750_Init(void)
{
    uint8_t cmd = 0x10;   /* continuous high-resolution mode */
    HAL_I2C_Master_Transmit(&hi2c1, BH1750_ADDR, &cmd, 1, I2C_TIMEOUT_MS);
}

void BME280_Init(void)
{
    uint8_t data;

    /* CONFIG must be written while the sensor is still in sleep mode,
     * otherwise the write may be ignored - so it now goes first. */
    data = 0xA0;   /* standby 1000 ms, filter off */
    HAL_I2C_Mem_Write(&hi2c1, BME280_ADDR, CONFIG, 1, &data, 1, I2C_TIMEOUT_MS);

    data = 0x01;   /* humidity x1 (takes effect after CTRL_MEAS write) */
    HAL_I2C_Mem_Write(&hi2c1, BME280_ADDR, CTRL_HUM, 1, &data, 1, I2C_TIMEOUT_MS);

    data = 0x27;   /* temp x1, press x1, normal mode */
    HAL_I2C_Mem_Write(&hi2c1, BME280_ADDR, CTRL_MEAS, 1, &data, 1, I2C_TIMEOUT_MS);

    BME280_Read_Calib();
}

bool BME280_Read_Raw(int32_t *temp, int32_t *press, int32_t *hum)
{
    uint8_t data[8];
    if (HAL_I2C_Mem_Read(&hi2c1, BME280_ADDR, PRESS_MSB, 1, data, 8, I2C_TIMEOUT_MS) != HAL_OK)
    {
        *temp = 0; *press = 0; *hum = 0;
        return false;
    }

    *press = ((int32_t)data[0]<<12) | ((int32_t)data[1]<<4) | (data[2]>>4);
    *temp  = ((int32_t)data[3]<<12) | ((int32_t)data[4]<<4) | (data[5]>>4);
    *hum   = ((int32_t)data[6]<<8)  | data[7];
    return true;
}

/* ---- Bosch reference compensation (BME280 datasheet, section 4.2.3) ----
 * Used on the node ONLY to detect big changes. Raw values + calibration
 * are still transmitted, so the gateway's existing decoding is unchanged. */
static int32_t BME280_Compensate_T(int32_t adc_T)       /* returns 0.01 degC */
{
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) *
                      ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
    t_fine = var1 + var2;
    return (t_fine * 5 + 128) >> 8;
}

static uint32_t BME280_Compensate_P(int32_t adc_P)      /* returns Pa in Q24.8 */
{
    int64_t var1, var2, p;
    var1 = ((int64_t)t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)dig_P6;
    var2 = var2 + ((var1 * (int64_t)dig_P5) << 17);
    var2 = var2 + (((int64_t)dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)dig_P3) >> 8) + ((var1 * (int64_t)dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)dig_P1) >> 33;
    if (var1 == 0) return 0;   /* avoid division by zero */
    p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)dig_P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)dig_P7) << 4);
    return (uint32_t)p;
}

static uint32_t BME280_Compensate_H(int32_t adc_H)      /* returns %RH in Q22.10 */
{
    int32_t v = (t_fine - ((int32_t)76800));
    v = (((((adc_H << 14) - (((int32_t)dig_H4) << 20) - (((int32_t)dig_H5) * v)) +
           ((int32_t)16384)) >> 15) *
         (((((((v * ((int32_t)dig_H6)) >> 10) *
              (((v * ((int32_t)dig_H3)) >> 11) + ((int32_t)32768))) >> 10) +
            ((int32_t)2097152)) * ((int32_t)dig_H2) + 8192) >> 14));
    v = (v - (((((v >> 15) * (v >> 15)) >> 7) * ((int32_t)dig_H1)) >> 4));
    v = (v < 0) ? 0 : v;
    v = (v > 419430400) ? 419430400 : v;
    return (uint32_t)(v >> 12);
}

bool BH1750_Read_Raw(uint16_t *raw)
{
    uint8_t data[2];
    if (HAL_I2C_Master_Receive(&hi2c1, BH1750_ADDR, data, 2, I2C_TIMEOUT_MS) != HAL_OK)
    {
        *raw = 0;
        return false;
    }
    *raw = (uint16_t)((data[0] << 8) | data[1]);
    return true;
}

/* ---- pH sensor: port of phSensor.ino ----
 * 10 samples 30 ms apart, sort, average the middle 6, convert to volts,
 * then pH = -5.70 * V + calibration_value. */
float PH_Read(float *voltage_out)
{
    uint16_t buf[PH_SAMPLES];

    for (int i = 0; i < PH_SAMPLES; i++)
    {
        buf[i] = 0;
        HAL_ADC_Start(&hadc1);
        if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
        {
            buf[i] = (uint16_t)HAL_ADC_GetValue(&hadc1);
        }
        HAL_ADC_Stop(&hadc1);
        HAL_Delay(PH_SAMPLE_DELAY_MS);
    }

    /* Sort samples (same as the .ino) */
    for (int i = 0; i < PH_SAMPLES - 1; i++)
    {
        for (int j = i + 1; j < PH_SAMPLES; j++)
        {
            if (buf[i] > buf[j])
            {
                uint16_t t = buf[i];
                buf[i] = buf[j];
                buf[j] = t;
            }
        }
    }

    /* Average the middle 6 samples */
    uint32_t sum = 0;
    for (int i = 2; i < 8; i++)
    {
        sum += buf[i];
    }
    float avg_adc = (float)sum / 6.0f;

    float voltage = avg_adc * PH_ADC_VREF / PH_ADC_MAX * PH_DIVIDER_RATIO;
    if (voltage_out) *voltage_out = voltage;

    return PH_SLOPE * voltage + PH_OFFSET;
}

/* ================= READ / DETECT / BUILD ================= */
static void Sensors_ReadAll(Readings *r)
{
    static bool     have_prev   = false;
    static uint32_t prev_ms     = 0;
    static uint32_t prev_pulses = 0;

    memset(r, 0, sizeof(*r));

    /* BME280 */
    r->bme_ok = BME280_Read_Raw(&r->temp_raw, &r->press_raw, &r->hum_raw);
    if (r->bme_ok)
    {
        int32_t  t_x100 = BME280_Compensate_T(r->temp_raw);   /* must run first: sets t_fine */
        uint32_t p_q8   = BME280_Compensate_P(r->press_raw);
        uint32_t h_q10  = BME280_Compensate_H(r->hum_raw);
        r->temp_c    = (float)t_x100 / 100.0f;
        r->press_hpa = ((float)p_q8 / 256.0f) / 100.0f;
        r->hum_pct   = (float)h_q10 / 1024.0f;
    }

    /* BH1750 */
    r->light_ok = BH1750_Read_Raw(&r->light_raw);
    if (r->light_ok)
    {
        r->lux = (float)r->light_raw / 1.2f;
    }

    /* pH (ADC) */
    r->ph = PH_Read(&r->ph_volt);

    /* Wind over the last sample window (for change detection) */
    uint32_t now    = HAL_GetTick();
    uint32_t pulses = wind_pulse_count;
    if (have_prev)
    {
        r->wind_mps = Wind_Speed_From_Pulses(pulses - prev_pulses, now - prev_ms);
    }
    prev_ms     = now;
    prev_pulses = pulses;
    have_prev   = true;

    /* Rain */
    r->rain_tips = rain_tip_count;
}

static uint32_t Detect_Big_Change(const Readings *now, const Readings *ref)
{
    uint32_t m = 0;

    if (now->bme_ok && ref->bme_ok)
    {
        if (absf(now->temp_c    - ref->temp_c)    >= CHG_TEMP_C)    m |= CHG_BIT_TEMP;
        if (absf(now->hum_pct   - ref->hum_pct)   >= CHG_HUM_PCT)   m |= CHG_BIT_HUM;
        if (absf(now->press_hpa - ref->press_hpa) >= CHG_PRESS_HPA) m |= CHG_BIT_PRESS;
    }

    if (now->light_ok && ref->light_ok)
    {
        float lim = ref->lux * CHG_LUX_REL;
        if (lim < CHG_LUX_ABS) lim = CHG_LUX_ABS;
        if (absf(now->lux - ref->lux) >= lim) m |= CHG_BIT_LIGHT;
    }

    if (absf(now->wind_mps - ref->wind_mps) >= CHG_WIND_MPS) m |= CHG_BIT_WIND;
    if (absf(now->ph - ref->ph) >= CHG_PH)                   m |= CHG_BIT_PH;
    if ((now->rain_tips - ref->rain_tips) >= CHG_RAIN_TIPS)  m |= CHG_BIT_RAIN;

    return m;
}

static void Build_Payload(const Readings *r, float wind_avg_mps, uint16_t seq, uint8_t flags)
{
    memset(&payload, 0, sizeof(payload));

    payload.temp_raw  = r->temp_raw;
    payload.press_raw = r->press_raw;
    payload.hum_raw   = r->hum_raw;
    payload.light_raw = r->light_raw;

    /* pH * 100, rounded, clamped to int16 */
    float ph100 = r->ph * 100.0f;
    if (ph100 >  32767.0f) ph100 =  32767.0f;
    if (ph100 < -32768.0f) ph100 = -32768.0f;
    payload.ph_x100 = (int16_t)(ph100 + ((ph100 >= 0.0f) ? 0.5f : -0.5f));

    /* Wind m/s * 100, clamped to uint16 */
    float w100 = wind_avg_mps * 100.0f + 0.5f;
    if (w100 > 65535.0f) w100 = 65535.0f;
    payload.wind_speed_x100 = (uint16_t)w100;

    /* Rainfall mm * 100 (cumulative since boot) */
    payload.rain_mm_x100 = (uint32_t)((float)r->rain_tips * (RAIN_MM_PER_TIP * 100.0f) + 0.5f);

    /* Copy BME calibration */
    payload.dig_T1 = dig_T1;
    payload.dig_T2 = dig_T2;
    payload.dig_T3 = dig_T3;
    payload.dig_P1 = dig_P1;
    payload.dig_P2 = dig_P2;
    payload.dig_P3 = dig_P3;
    payload.dig_P4 = dig_P4;
    payload.dig_P5 = dig_P5;
    payload.dig_P6 = dig_P6;
    payload.dig_P7 = dig_P7;
    payload.dig_P8 = dig_P8;
    payload.dig_P9 = dig_P9;
    payload.dig_H1 = dig_H1;
    payload.dig_H2 = dig_H2;
    payload.dig_H3 = dig_H3;
    payload.dig_H4 = dig_H4;
    payload.dig_H5 = dig_H5;
    payload.dig_H6 = dig_H6;

    payload.seq   = seq;
    payload.flags = flags;
}

/* ================= DEBUG PRINTING =================
 * newlib-nano has no %f by default, so floats are formatted by hand. */
static const char *fmt_fixed(char *out, size_t n, float v, uint8_t decimals)
{
    int32_t scale = (decimals == 3) ? 1000 : 100;
    int32_t x = (int32_t)(v * (float)scale + ((v >= 0.0f) ? 0.5f : -0.5f));
    const char *sign = "";
    if (x < 0) { sign = "-"; x = -x; }
    if (decimals == 3)
        snprintf(out, n, "%s%ld.%03ld", sign, (long)(x / scale), (long)(x % scale));
    else
        snprintf(out, n, "%s%ld.%02ld", sign, (long)(x / scale), (long)(x % scale));
    return out;
}

static void Print_Readings(const Readings *r, float wind_avg_mps, uint16_t seq, bool fast)
{
    char b[200];
    char t[14], h[14], p[14], w[14], rn[14], ph[14], v[14];

    snprintf(b, sizeof(b),
             "#%u [%s] T=%sC H=%s%% P=%shPa L=%lulx Wind=%sm/s Rain=%smm pH=%s (%sV)%s%s\r\n",
             (unsigned)seq, fast ? "FAST" : "NORM",
             fmt_fixed(t,  sizeof(t),  r->temp_c, 2),
             fmt_fixed(h,  sizeof(h),  r->hum_pct, 2),
             fmt_fixed(p,  sizeof(p),  r->press_hpa, 2),
             (unsigned long)(r->lux + 0.5f),
             fmt_fixed(w,  sizeof(w),  wind_avg_mps, 2),
             fmt_fixed(rn, sizeof(rn), (float)r->rain_tips * RAIN_MM_PER_TIP, 2),
             fmt_fixed(ph, sizeof(ph), r->ph, 2),
             fmt_fixed(v,  sizeof(v),  r->ph_volt, 3),
             r->bme_ok   ? "" : " BME_ERR",
             r->light_ok ? "" : " LIGHT_ERR");
    uart_print(b);
}

static void Print_Change(uint32_t mask)
{
    char b[96];
    snprintf(b, sizeof(b), "   changed:%s%s%s%s%s%s%s\r\n",
             (mask & CHG_BIT_TEMP)  ? " temp"     : "",
             (mask & CHG_BIT_HUM)   ? " humidity" : "",
             (mask & CHG_BIT_PRESS) ? " pressure" : "",
             (mask & CHG_BIT_LIGHT) ? " light"    : "",
             (mask & CHG_BIT_WIND)  ? " wind"     : "",
             (mask & CHG_BIT_PH)    ? " pH"       : "",
             (mask & CHG_BIT_RAIN)  ? " rain"     : "");
    uart_print(b);
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
