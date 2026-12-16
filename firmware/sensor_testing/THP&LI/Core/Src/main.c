#include "main.h"

#include "string.h"
#include "stdio.h"

#define BME280_ADDR (0x76 << 1)
#define BH1750_ADDR (0x23 << 1)

void  BME280_Init(void);
void  BME280_Read_Calib(void);
void  BME280_Read_Raw(int32_t*, int32_t*, int32_t*);
float BME280_Comp_Temp(int32_t);
float BME280_Comp_Press(int32_t);
float BME280_Comp_Hum(int32_t);
void  BH1750_Init(void);
float BH1750_Read_Lux(void);

I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart2;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);

#define CTRL_HUM  0xF2
#define CTRL_MEAS 0xF4
#define CONFIG    0xF5
#define PRESS_MSB 0xF7

uint16_t dig_T1;
int16_t  dig_T2, dig_T3;
uint16_t dig_P1;
int16_t  dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
uint8_t  dig_H1;
int16_t  dig_H2;
uint8_t  dig_H3;
int16_t  dig_H4, dig_H5;
int8_t   dig_H6;

int32_t t_fine;

void BME280_Read_Calib(void)
{
    uint8_t calib[26];
    HAL_I2C_Mem_Read(&hi2c1, BME280_ADDR, 0x88, 1, calib, 26, HAL_MAX_DELAY);

    dig_T1 = (calib[1]<<8) | calib[0];
    dig_T2 = (calib[3]<<8) | calib[2];
    dig_T3 = (calib[5]<<8) | calib[4];

    dig_P1 = (calib[7]<<8)  | calib[6];
    dig_P2 = (calib[9]<<8)  | calib[8];
    dig_P3 = (calib[11]<<8) | calib[10];
    dig_P4 = (calib[13]<<8) | calib[12];
    dig_P5 = (calib[15]<<8) | calib[14];
    dig_P6 = (calib[17]<<8) | calib[16];
    dig_P7 = (calib[19]<<8) | calib[18];
    dig_P8 = (calib[21]<<8) | calib[20];
    dig_P9 = (calib[23]<<8) | calib[22];

    dig_H1 = calib[25];

    uint8_t hcalib[7];
    HAL_I2C_Mem_Read(&hi2c1, BME280_ADDR, 0xE1, 1, hcalib, 7, HAL_MAX_DELAY);

    dig_H2 = (hcalib[1]<<8) | hcalib[0];
    dig_H3 = hcalib[2];
    dig_H4 = (hcalib[3]<<4) | (hcalib[4] & 0x0F);
    dig_H5 = (hcalib[5]<<4) | (hcalib[4] >> 4);
    dig_H6 = hcalib[6];
}

void BME280_Init(void)
{
    uint8_t data;

    data = 0x01;
    HAL_I2C_Mem_Write(&hi2c1, BME280_ADDR, CTRL_HUM, 1, &data, 1, HAL_MAX_DELAY);

    data = 0x27;
    HAL_I2C_Mem_Write(&hi2c1, BME280_ADDR, CTRL_MEAS, 1, &data, 1, HAL_MAX_DELAY);

    data = 0xA0;
    HAL_I2C_Mem_Write(&hi2c1, BME280_ADDR, CONFIG, 1, &data, 1, HAL_MAX_DELAY);

    BME280_Read_Calib();
}

void BME280_Read_Raw(int32_t *temp, int32_t *press, int32_t *hum)
{
    uint8_t data[8];

    HAL_I2C_Mem_Read(&hi2c1, BME280_ADDR, PRESS_MSB, 1, data, 8, HAL_MAX_DELAY);

    *press = (data[0]<<12) | (data[1]<<4) | (data[2]>>4);
    *temp  = (data[3]<<12) | (data[4]<<4) | (data[5]>>4);
    *hum   = (data[6]<<8)  | data[7];
}

float BME280_Comp_Temp(int32_t adc_T)
{
    float var1 = ((adc_T/16384.0 - dig_T1/1024.0) * dig_T2);
    float var2 = (((adc_T/131072.0 - dig_T1/8192.0) *
                  (adc_T/131072.0 - dig_T1/8192.0)) * dig_T3);

    t_fine = (int32_t)(var1 + var2);
    return (var1 + var2) / 5120.0;
}

float BME280_Comp_Press(int32_t adc_P)
{
    float var1, var2, p;

    var1 = (t_fine/2.0) - 64000.0;
    var2 = var1*var1*dig_P6/32768.0;
    var2 = var2 + var1*dig_P5*2.0;
    var2 = (var2/4.0) + (dig_P4*65536.0);
    var1 = (dig_P3*var1*var1/524288.0 + dig_P2*var1)/524288.0;
    var1 = (1.0 + var1/32768.0)*dig_P1;

    if (var1 == 0) return 0;

    p = 1048576.0 - adc_P;
    p = (p - var2/4096.0)*6250.0/var1;
    var1 = dig_P9*p*p/2147483648.0;
    var2 = p*dig_P8/32768.0;

    return p + (var1 + var2 + dig_P7)/16.0;
}

float BME280_Comp_Hum(int32_t adc_H)
{
    float h = t_fine - 76800.0;

    h = (adc_H - (dig_H4*64.0 + dig_H5/16384.0*h)) *
        (dig_H2/65536.0 * (1.0 + dig_H6/67108864.0*h *
        (1.0 + dig_H3/67108864.0*h)));

    h = h * (1.0 - dig_H1*h/524288.0);

    if (h > 100.0) h = 100.0;
    if (h < 0.0)   h = 0.0;

    return h;
}

void BH1750_Init(void)
{
    uint8_t cmd = 0x10;
    HAL_I2C_Master_Transmit(&hi2c1, BH1750_ADDR, &cmd, 1, HAL_MAX_DELAY);
}

float BH1750_Read_Lux(void)
{
    uint8_t data[2];
    uint16_t raw;

    HAL_I2C_Master_Receive(&hi2c1, BH1750_ADDR, data, 2, HAL_MAX_DELAY);

    raw = (data[0] << 8) | data[1];
    return raw / 1.2;
}

int main(void)
{
  HAL_Init();

  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();

  BH1750_Init();
  BME280_Init();

  int32_t t_raw, p_raw, h_raw;
  float temp, press, hum;
  float lux;
  char msg[100];

  while (1)
  {
    BME280_Read_Raw(&t_raw, &p_raw, &h_raw);

    temp  = BME280_Comp_Temp(t_raw);
    press = BME280_Comp_Press(p_raw) / 100.0;
    hum   = BME280_Comp_Hum(h_raw);

    lux = BH1750_Read_Lux();

    sprintf(msg,
      "T: %.2f C | H: %.2f %% | P: %.2f hPa | L: %.2f lux\r\n",
      temp, hum, press, lux);

    HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);

    HAL_Delay(3000);
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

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

static void MX_I2C1_Init(void)
{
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

  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_USART2_UART_Init(void)
{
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
}

static void MX_GPIO_Init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef  USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif
