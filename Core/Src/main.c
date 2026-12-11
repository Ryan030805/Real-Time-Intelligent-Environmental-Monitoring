/* Includes */

#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include <stdlib.h>


/* Peripheral handles */

ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart1;



/* Function prototypes */

void SystemClock_Config(void);

void Error_Handler(void);

static void MX_GPIO_Init(void);

static void MX_ADC1_Init(void);

static void MX_I2C1_Init(void);

static void MX_USART1_UART_Init(void);



/* Sensor values */

static uint16_t ldr_value = 0;

static uint16_t rain_value = 0;

static float temperature = 0.0f;

static float humidity = 0.0f;

static uint8_t dht_ok = 0;



/* OLED configuration for SH1106 */

#define OLED_WIDTH       128U

#define OLED_PAGES       8U

#define OLED_ADDR1       (0x3CU << 1)

#define OLED_ADDR2       (0x3DU << 1)

#define OLED_TIMEOUT     100U



static uint8_t oled_addr = OLED_ADDR1;

static uint8_t oled_ready = 0;

static uint8_t oled_buffer[OLED_WIDTH * OLED_PAGES];



/* Small 5x7 font: space, A-Z, 0-9, and punctuation */

static const char font_chars[] =

    " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789:.-/%";



static const uint8_t font[][5] = {

    {0,0,0,0,0},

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

    {0x07,0x08,0x70,0x08,0x07}, /* Y */

    {0x61,0x51,0x49,0x45,0x43}, /* Z */

    {0x3E,0x51,0x49,0x45,0x3E}, /* 0 */

    {0x00,0x42,0x7F,0x40,0x00}, /* 1 */

    {0x42,0x61,0x51,0x49,0x46}, /* 2 */

    {0x21,0x41,0x45,0x4B,0x31}, /* 3 */

    {0x18,0x14,0x12,0x7F,0x10}, /* 4 */

    {0x27,0x45,0x45,0x45,0x39}, /* 5 */

    {0x3C,0x4A,0x49,0x49,0x30}, /* 6 */

    {0x01,0x71,0x09,0x05,0x03}, /* 7 */

    {0x36,0x49,0x49,0x49,0x36}, /* 8 */

    {0x06,0x49,0x49,0x29,0x1E}, /* 9 */

    {0x00,0x36,0x36,0x00,0x00}, /* : */

    {0x00,0x60,0x60,0x00,0x00}, /* . */

    {0x08,0x08,0x08,0x08,0x08}, /* - */

    {0x20,0x10,0x08,0x04,0x02}, /* / */

    {0x23,0x13,0x08,0x64,0x62}  /* % */

};



/* DWT cycle counter for microsecond timing */

static void DWT_Init(void)

{

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0;

    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

}



static void delay_us(uint32_t us)

{

    uint32_t start = DWT->CYCCNT;

    uint32_t ticks =

        us * (HAL_RCC_GetHCLKFreq() / 1000000U);



    while ((DWT->CYCCNT - start) < ticks) {

    }

}



/* Read ADC channel */

static uint16_t ADC_Read_Channel(uint32_t channel)

{

    ADC_ChannelConfTypeDef config = {0};



    config.Channel = channel;

    config.Rank = ADC_REGULAR_RANK_1;

    config.SamplingTime = ADC_SAMPLETIME_71CYCLES_5;



    if (HAL_ADC_ConfigChannel(&hadc1, &config) != HAL_OK)

        return 0;



    if (HAL_ADC_Start(&hadc1) != HAL_OK)

        return 0;



    if (HAL_ADC_PollForConversion(&hadc1, 20) != HAL_OK) {

        HAL_ADC_Stop(&hadc1);

        return 0;

    }



    uint16_t value = (uint16_t)HAL_ADC_GetValue(&hadc1);

    HAL_ADC_Stop(&hadc1);

    return value;

}



/* DHT22 pin configuration: PB0 */
static void DHT_Pin_Output(void)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = DHT22_Data_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);
}
static void DHT_Pin_Input(void)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = DHT22_Data_Pin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);
}
static uint8_t DHT_Wait_Level(GPIO_PinState level, uint32_t timeout_us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles_per_us = HAL_RCC_GetHCLKFreq() / 1000000U;
    uint32_t limit = timeout_us * cycles_per_us;
    while (HAL_GPIO_ReadPin(GPIOB, DHT22_Data_Pin) != level)
        if ((uint32_t)(DWT->CYCCNT - start) >= limit) return 0;
    return 1;
}
static uint8_t DHT22_Read(float *temp, float *humid)
{
    uint8_t data[5] = {0};
    uint32_t cycles_per_us = HAL_RCC_GetHCLKFreq() / 1000000U;
    if (!temp || !humid || !cycles_per_us) return 0;

    DHT_Pin_Output();
    HAL_GPIO_WritePin(GPIOB, DHT22_Data_Pin, GPIO_PIN_RESET);
    HAL_Delay(2);
    HAL_GPIO_WritePin(GPIOB, DHT22_Data_Pin, GPIO_PIN_SET);
    delay_us(30);
    DHT_Pin_Input();

    if (!DHT_Wait_Level(GPIO_PIN_RESET, 150U)) return 0;
    if (!DHT_Wait_Level(GPIO_PIN_SET, 150U)) return 0;
    if (!DHT_Wait_Level(GPIO_PIN_RESET, 150U)) return 0;

    for (uint8_t i = 0; i < 40U; i++)
    {
        if (!DHT_Wait_Level(GPIO_PIN_SET, 100U)) return 0;
        uint32_t pulse_start = DWT->CYCCNT;
        if (!DHT_Wait_Level(GPIO_PIN_RESET, 100U)) return 0;
        uint32_t high_us = (uint32_t)(DWT->CYCCNT - pulse_start) / cycles_per_us;
        data[i / 8U] <<= 1;
        if (high_us > 45U) data[i / 8U] |= 1U;
    }
    if ((uint8_t)(data[0] + data[1] + data[2] + data[3]) != data[4]) return 0;

    uint16_t rh = ((uint16_t)data[0] << 8) | data[1];
    uint16_t rt = ((uint16_t)(data[2] & 0x7FU) << 8) | data[3];
    *humid = (float)rh / 10.0f;
    *temp = (float)rt / 10.0f;
    if (data[2] & 0x80U) *temp = -*temp;
    if (*humid > 100.0f || *temp > 80.0f || *temp < -40.0f) return 0;
    return 1;
}

/* OLED command */

static HAL_StatusTypeDef OLED_Command(uint8_t command)

{

    uint8_t packet[2] = {0x00, command};



    return HAL_I2C_Master_Transmit(

        &hi2c1, oled_addr, packet, 2, OLED_TIMEOUT);

}



/* Initialize SH1106 OLED */

static uint8_t SH1106_Init(void)

{

    if (HAL_I2C_IsDeviceReady(

            &hi2c1, OLED_ADDR1, 3, OLED_TIMEOUT) == HAL_OK) {

        oled_addr = OLED_ADDR1;

    } else if (HAL_I2C_IsDeviceReady(

                   &hi2c1, OLED_ADDR2, 3, OLED_TIMEOUT) == HAL_OK) {

        oled_addr = OLED_ADDR2;

    } else {

        return 0;

    }



    const uint8_t commands[] = {

        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00,

        0x40, 0xAD, 0x8B, 0xA1, 0xC8, 0xDA, 0x12,

        0x81, 0x7F, 0xD9, 0x22, 0xDB, 0x35,

        0xA4, 0xA6, 0xAF

    };



    for (uint32_t i = 0; i < sizeof(commands); i++) {

        if (OLED_Command(commands[i]) != HAL_OK)

            return 0;

    }



    memset(oled_buffer, 0, sizeof(oled_buffer));

    return 1;

}



static const uint8_t *OLED_GetGlyph(char c)

{

    if (c >= 'a' && c <= 'z')

        c = (char)(c - 'a' + 'A');



    const char *pos = strchr(font_chars, c);



    if (pos == NULL)

        pos = strchr(font_chars, ' ');



    return font[(uint32_t)(pos - font_chars)];

}



static void SH1106_Clear(void)

{

    memset(oled_buffer, 0, sizeof(oled_buffer));

}



static void SH1106_WriteText(uint8_t x, uint8_t row,

                             const char *text)

{

    if (row >= OLED_PAGES || x >= OLED_WIDTH || text == NULL)

        return;



    uint16_t column = x;



    while (*text != '\0' && (column + 5U) < OLED_WIDTH) {

        const uint8_t *glyph = OLED_GetGlyph(*text++);



        for (uint8_t i = 0; i < 5; i++) {

            oled_buffer[(uint16_t)row * OLED_WIDTH +

                        column + i] = glyph[i];

        }



        oled_buffer[(uint16_t)row * OLED_WIDTH +

                    column + 5] = 0;



        column += 6;

    }

}



static void SH1106_Refresh(void)

{

    uint8_t packet[OLED_WIDTH + 1];



    if (!oled_ready)

        return;



    packet[0] = 0x40;



    for (uint8_t page = 0; page < OLED_PAGES; page++) {

        if (OLED_Command((uint8_t)(0xB0 | page)) != HAL_OK)

            return;



        if (OLED_Command(0x02) != HAL_OK)

            return;



        if (OLED_Command(0x10) != HAL_OK)

            return;



        memcpy(&packet[1],

               &oled_buffer[(uint16_t)page * OLED_WIDTH],

               OLED_WIDTH);



        if (HAL_I2C_Master_Transmit(

                &hi2c1, oled_addr, packet, sizeof(packet),

                OLED_TIMEOUT) != HAL_OK)

            return;

    }

}



static void SH1106_ShowSensors(uint16_t ldr, uint16_t rain,
                               float temp, float humid,
                               uint8_t dht_valid, uint8_t anomaly)
{
    char line[22];
    SH1106_Clear();
    SH1106_WriteText(0, 0, "ENV MONITOR");
    if (dht_valid)
    {
        int t10 = (int)(temp * 10.0f);
        int at10 = (t10 < 0) ? -t10 : t10;
        int h = (int)(humid + 0.5f);
        snprintf(line, sizeof(line), "T:%s%d.%dC",
                 (t10 < 0) ? "-" : "", at10 / 10, at10 % 10);
        SH1106_WriteText(0, 1, line);
        snprintf(line, sizeof(line), "H:%d%%", h);
        SH1106_WriteText(0, 2, line);
    }
    else
    {
        SH1106_WriteText(0, 1, "TEMP: --.- C");
        SH1106_WriteText(0, 2, "HUM: -- %");
    }
    snprintf(line, sizeof(line), "LDR:%u", (unsigned int)ldr);
    SH1106_WriteText(0, 3, line);
    snprintf(line, sizeof(line), "RAIN:%u", (unsigned int)rain);
    SH1106_WriteText(0, 4, line);
    SH1106_WriteText(0, 5, dht_valid ? "DHT: OK" : "DHT: ERROR");
    SH1106_WriteText(0, 6, anomaly ? "STATUS: ALERT" : "STATUS: NORMAL");
    SH1106_WriteText(0, 7, "STM32F103C8T6");
    SH1106_Refresh();
}

/* Main application */



int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_ADC1_Init();
    MX_I2C1_Init();
    MX_USART1_UART_Init();

    DWT_Init();

    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
        Error_Handler();

    HAL_GPIO_WritePin(GPIOB, Alert_LED_Pin, GPIO_PIN_RESET);

    oled_ready = SH1106_Init();

    if (oled_ready)
    {
        SH1106_Clear();
        SH1106_WriteText(0, 0, "OLED DETECTED");
        SH1106_WriteText(0, 2, "DISPLAY TEST");
        SH1106_Refresh();
    }
    else
    {
        uint8_t msg[] = "OLED NOT FOUND\r\n";
        HAL_UART_Transmit(&huart1, msg, sizeof(msg) - 1, 100);
    }

    if (oled_ready)
    {
        SH1106_Clear();
        SH1106_WriteText(0, 0, "ENV MONITOR");
        SH1106_WriteText(0, 2, "STARTING...");
        SH1106_Refresh();
    }

    /* Baseline values */
    uint16_t baseline_ldr = 0;
    uint16_t baseline_rain = 0;

    float baseline_temp = 0.0f;
    float baseline_humidity = 0.0f;

    uint8_t baseline_ready = 0;

    uint32_t baseline_time = HAL_GetTick();

    /* Monitoring configuration */
    const uint32_t BASELINE_INTERVAL = 3600000U;

    const float TEMP_THRESHOLD = 2.0f;
    const float HUM_THRESHOLD = 10.0f;

    const int32_t LDR_THRESHOLD = 300;
    const int32_t RAIN_THRESHOLD = 500;

    while (1)
    {
        /* Read sensors */
        ldr_value = ADC_Read_Channel(ADC_CHANNEL_0);
        rain_value = ADC_Read_Channel(ADC_CHANNEL_1);

        dht_ok = DHT22_Read(&temperature, &humidity);

        /* Reset anomaly for every sampling cycle */
        uint8_t anomaly = 0;

        /* Check DHT22 validity */
        if (!dht_ok)
        {
            anomaly = 1;
        }
        else if (temperature < -10.0f ||
                 temperature > 50.0f ||
                 humidity < 0.0f ||
                 humidity > 100.0f)
        {
            anomaly = 1;
            dht_ok = 0;
        }

        /* Capture initial baseline */
        if (!baseline_ready && dht_ok)
        {
            baseline_temp = temperature;
            baseline_humidity = humidity;

            baseline_ldr = ldr_value;
            baseline_rain = rain_value;

            baseline_ready = 1;
            baseline_time = HAL_GetTick();

            if (oled_ready)
            {
                SH1106_Clear();
                SH1106_WriteText(0, 0, "BASELINE SET");
                SH1106_WriteText(0, 2, "MONITORING...");
                SH1106_Refresh();
            }
        }

        /* Compare current readings with fixed baseline */
        if (baseline_ready)
        {
            /* Temperature and humidity checks */
            if (dht_ok)
            {
                /* Temperature change greater than 2 degrees */
                if (fabsf(temperature - baseline_temp) >
                    TEMP_THRESHOLD)
                {
                    anomaly = 1;
                }

                /* Humidity increase greater than 10 percentage points */
                if ((humidity - baseline_humidity) > HUM_THRESHOLD)
                {
                    anomaly = 1;
                }
            }

            /* LDR change greater than 300 */
            int32_t ldr_difference =
                (int32_t)ldr_value - (int32_t)baseline_ldr;

            if (abs(ldr_difference) > LDR_THRESHOLD)
            {
                anomaly = 1;
            }

            /* Rain ADC decrease by at least 500 */
            if (((int32_t)baseline_rain - (int32_t)rain_value)
                >= RAIN_THRESHOLD)
            {
                anomaly = 1;
            }

            /* Hourly baseline recalibration */
            if ((HAL_GetTick() - baseline_time) >= BASELINE_INTERVAL
                && dht_ok && anomaly == 0)
            {
                baseline_temp = temperature;
                baseline_humidity = humidity;

                baseline_ldr = ldr_value;
                baseline_rain = rain_value;

                baseline_time = HAL_GetTick();
            }
        }

        /* Alert LED */
        HAL_GPIO_WritePin(
            GPIOB,
            Alert_LED_Pin,
            anomaly ? GPIO_PIN_SET : GPIO_PIN_RESET
        );

        /* OLED display */
        if (oled_ready)
        {
            SH1106_ShowSensors(
                ldr_value,
                rain_value,
                temperature,
                humidity,
                dht_ok,
                anomaly
            );
        }

        /* UART transmission */
        char message[160];

        int t10 = (int)(temperature * 10.0f);
        int h10 = (int)(humidity * 10.0f);

        int abs_t10 = (t10 < 0) ? -t10 : t10;

        char tbuf[12];
        char hbuf[12];

        snprintf(
            tbuf,
            sizeof(tbuf),
            "%s%d.%d",
            (t10 < 0) ? "-" : "",
            abs_t10 / 10,
            abs_t10 % 10
        );

        snprintf(
            hbuf,
            sizeof(hbuf),
            "%d.%d",
            h10 / 10,
            (h10 < 0 ? -h10 : h10) % 10
        );

        int length = snprintf(
            message,
            sizeof(message),
            "TEMP=%s,HUM=%s,DHT_OK=%u,LDR=%u,RAIN=%u,ANOMALY=%u\r\n",
            dht_ok ? tbuf : "",
            dht_ok ? hbuf : "",
            (unsigned int)dht_ok,
            (unsigned int)ldr_value,
            (unsigned int)rain_value,
            (unsigned int)anomaly
        );

        if (length > 0 && length < (int)sizeof(message))
        {
            HAL_UART_Transmit(
                &huart1,
                (uint8_t *)message,
                (uint16_t)length,
                100
            );
        }

        /* Sample every 60 seconds */
        HAL_Delay(60000U);
    }
}





/* 72 MHz system clock from an 8 MHz HSE crystal */

void SystemClock_Config(void)

{

    RCC_OscInitTypeDef osc = {0};

    RCC_ClkInitTypeDef clk = {0};

    RCC_PeriphCLKInitTypeDef periph = {0};



    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;

    osc.HSEState = RCC_HSE_ON;

    osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;

    osc.HSIState = RCC_HSI_ON;

    osc.PLL.PLLState = RCC_PLL_ON;

    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;

    osc.PLL.PLLMUL = RCC_PLL_MUL9;



    if (HAL_RCC_OscConfig(&osc) != HAL_OK)

        Error_Handler();



    clk.ClockType = RCC_CLOCKTYPE_HCLK |

                    RCC_CLOCKTYPE_SYSCLK |

                    RCC_CLOCKTYPE_PCLK1 |

                    RCC_CLOCKTYPE_PCLK2;



    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;

    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;

    clk.APB1CLKDivider = RCC_HCLK_DIV2;

    clk.APB2CLKDivider = RCC_HCLK_DIV1;



    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK)

        Error_Handler();



    periph.PeriphClockSelection = RCC_PERIPHCLK_ADC;

    periph.AdcClockSelection = RCC_ADCPCLK2_DIV6;



    if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK)

        Error_Handler();

}



/* ADC1 initialization */

static void MX_ADC1_Init(void)

{

    ADC_ChannelConfTypeDef config = {0};



    hadc1.Instance = ADC1;

    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;

    hadc1.Init.ContinuousConvMode = DISABLE;

    hadc1.Init.DiscontinuousConvMode = DISABLE;

    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;

    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;

    hadc1.Init.NbrOfConversion = 1;



    if (HAL_ADC_Init(&hadc1) != HAL_OK)

        Error_Handler();



    config.Channel = ADC_CHANNEL_0;

    config.Rank = ADC_REGULAR_RANK_1;

    config.SamplingTime = ADC_SAMPLETIME_71CYCLES_5;



    if (HAL_ADC_ConfigChannel(&hadc1, &config) != HAL_OK)

        Error_Handler();

}



/* I2C1 initialization: PB6=SCL, PB7=SDA */

static void MX_I2C1_Init(void)

{

    hi2c1.Instance = I2C1;

    hi2c1.Init.ClockSpeed = 100000;

    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;

    hi2c1.Init.OwnAddress1 = 0;

    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;

    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;

    hi2c1.Init.OwnAddress2 = 0;

    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;

    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;



    if (HAL_I2C_Init(&hi2c1) != HAL_OK)

        Error_Handler();

}



/* USART1 initialization: PA9 TX, PA10 RX, 9600 baud */

static void MX_USART1_UART_Init(void)

{

    huart1.Instance = USART1;

    huart1.Init.BaudRate = 9600;

    huart1.Init.WordLength = UART_WORDLENGTH_8B;

    huart1.Init.StopBits = UART_STOPBITS_1;

    huart1.Init.Parity = UART_PARITY_NONE;

    huart1.Init.Mode = UART_MODE_TX_RX;

    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;

    huart1.Init.OverSampling = UART_OVERSAMPLING_16;



    if (HAL_UART_Init(&huart1) != HAL_OK)

        Error_Handler();

}



/* GPIO initialization */

static void MX_GPIO_Init(void)

{

    GPIO_InitTypeDef gpio = {0};



    __HAL_RCC_AFIO_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();

    __HAL_RCC_GPIOB_CLK_ENABLE();



    HAL_GPIO_WritePin(GPIOB,

        DHT22_Data_Pin | Alert_LED_Pin, GPIO_PIN_RESET);



    gpio.Pin = DHT22_Data_Pin;

    gpio.Mode = GPIO_MODE_OUTPUT_OD;

    gpio.Pull = GPIO_PULLUP;

    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOB, &gpio);



    gpio.Pin = Alert_LED_Pin;

    gpio.Mode = GPIO_MODE_OUTPUT_PP;

    gpio.Pull = GPIO_NOPULL;

    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOB, &gpio);

}



/* Error handler */

void Error_Handler(void)

{

    __disable_irq();



    while (1) {

    }

}



#ifdef USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)

{

    (void)file;

    (void)line;

}

#endif
