#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* Timer handles */
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

/* LCD connections */
#define LCD_RS_PORT GPIOB
#define LCD_RS_PIN  GPIO_PIN_0

#define LCD_EN_PORT GPIOB
#define LCD_EN_PIN  GPIO_PIN_1

#define LCD_D4_PORT GPIOB
#define LCD_D4_PIN  GPIO_PIN_10

#define LCD_D5_PORT GPIOB
#define LCD_D5_PIN  GPIO_PIN_12

#define LCD_D6_PORT GPIOB
#define LCD_D6_PIN  GPIO_PIN_13

#define LCD_D7_PORT GPIOB
#define LCD_D7_PIN  GPIO_PIN_14

/* LED and buzzer */
#define GREEN_LED_PORT GPIOA
#define GREEN_LED_PIN  GPIO_PIN_8

#define RED_LED_PORT GPIOA
#define RED_LED_PIN  GPIO_PIN_9

#define BUZZER_PORT GPIOB
#define BUZZER_PIN  GPIO_PIN_8

/* Vehicle settings */
#define WHEEL_CIRCUMFERENCE_M  2.0f
#define PULSES_PER_REV         1.0f
#define OVERSPEED_LIMIT_KMH    60.0f
#define WHEEL_LOCK_MIN_SPEED_KMH 20.0f

/* Variables */
/* TIM4 provides the normal 100 ms wake-up. HAL_GetTick() in the main loop is
 * also used as a fallback so the display keeps updating if a simulator does
 * not deliver the TIM4 interrupt. */
volatile uint8_t timer_tick_pending = 0;

uint32_t total_pulses = 0;

volatile float vehicle_speed = 0.0f;
float distance_km = 0.0f;
uint8_t vehicle_stopped = 1;

static uint32_t sampled_counter = 0;
static float speed_at_pulse_loss = 0.0f;
static uint32_t abs_warning_ms = 0U;

/* Function prototypes */
void SystemClock_Config(void);

static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);

void LCD_Init(void);
void LCD_Command(uint8_t command);
void LCD_Data(uint8_t data);
void LCD_String(const char *str);
void LCD_SetCursor(uint8_t row, uint8_t col);
void LCD_SendNibble(uint8_t nibble);
void LCD_Enable(void);
static void LCD_WriteLine(uint8_t row, const char *text);
void LCD_Display(void);

static void Vehicle_Update(uint32_t pulse_difference,
                           uint32_t interval_ms,
                           uint32_t no_pulse_ms);
void Error_Handler(void);

/* Main program */
int main(void)
{
    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_TIM2_Init();
    MX_TIM4_Init();

    LCD_Init();

    LCD_Command(0x01);
    LCD_SetCursor(0, 0);
    LCD_String("VEHICLE SYSTEM");
    LCD_SetCursor(1, 0);
    LCD_String("INITIALIZING");

    HAL_Delay(1500);

    /* Show a valid stopped reading before the first measurement window. */
    Vehicle_Update(0U, 1000U, 1000U);
    LCD_Display();

    /* Enable TIM2 channel 2, the external pulse input on PA1. */
    if (HAL_TIM_IC_Start(&htim2, TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }
    sampled_counter = __HAL_TIM_GET_COUNTER(&htim2);

    /* Start TIM4 periodic interrupt */
    if (HAL_TIM_Base_Start_IT(&htim4) != HAL_OK)
    {
        Error_Handler();
    }

    uint32_t last_sample_ms = HAL_GetTick();
    uint32_t window_start_ms = last_sample_ms;
    uint32_t pulse_count_window = 0U;
    uint32_t no_pulse_ms = 0U;

    while (1)
    {
        uint32_t now_ms = HAL_GetTick();
        uint8_t timer_due;

        /* Read and clear the ISR flag atomically. */
        __disable_irq();
        timer_due = timer_tick_pending;
        timer_tick_pending = 0U;
        __enable_irq();

        if (timer_due || ((uint32_t)(now_ms - last_sample_ms) >= 100U))
        {
            uint32_t elapsed_ms = (uint32_t)(now_ms - last_sample_ms);

            /* A TIM4 event can arrive just before HAL_GetTick advances. */
            if (elapsed_ms == 0U)
            {
                continue;
            }

            last_sample_ms = now_ms;

            uint32_t current_counter = __HAL_TIM_GET_COUNTER(&htim2);
            uint32_t pulse_delta = current_counter - sampled_counter;
            sampled_counter = current_counter;
            pulse_count_window += pulse_delta;

            uint32_t previous_no_pulse_ms = no_pulse_ms;
            if (pulse_delta == 0U)
            {
                if (no_pulse_ms < 1000U)
                {
                    no_pulse_ms += elapsed_ms;
                    if (no_pulse_ms > 1000U)
                    {
                        no_pulse_ms = 1000U;
                    }
                }
            }
            else
            {
                no_pulse_ms = 0U;
                speed_at_pulse_loss = vehicle_speed;
            }

            if (abs_warning_ms > elapsed_ms)
            {
                abs_warning_ms -= elapsed_ms;
            }
            else
            {
                abs_warning_ms = 0U;
            }

            /* One sensor cannot prove wheel lock; this is a demo heuristic. */
            if ((previous_no_pulse_ms < 500U) &&
                (no_pulse_ms >= 500U) &&
                (speed_at_pulse_loss >= WHEEL_LOCK_MIN_SPEED_KMH))
            {
                abs_warning_ms = 2000U;
            }

            uint32_t window_ms = (uint32_t)(now_ms - window_start_ms);
            if (window_ms >= 1000U)
            {
                Vehicle_Update(pulse_count_window, window_ms, no_pulse_ms);
                pulse_count_window = 0U;
                window_start_ms = now_ms;
                LCD_Display();
            }
        }
    }
}

/* System clock: HSI 16 MHz -> PLL -> 84 MHz */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();

    __HAL_PWR_VOLTAGESCALING_CONFIG(
        PWR_REGULATOR_VOLTAGE_SCALE2
    );

    RCC_OscInitStruct.OscillatorType =
        RCC_OSCILLATORTYPE_HSI;

    RCC_OscInitStruct.HSIState = RCC_HSI_ON;

    RCC_OscInitStruct.HSICalibrationValue =
        RCC_HSICALIBRATION_DEFAULT;

    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 16;
    RCC_OscInitStruct.PLL.PLLN = 336;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
    RCC_OscInitStruct.PLL.PLLQ = 4;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 |
        RCC_CLOCKTYPE_PCLK2;

    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct,
                            FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* TIM2: External wheel pulse counter using TI2FP2 / PA1 */
static void MX_TIM2_Init(void)
{
    TIM_SlaveConfigTypeDef slave_config = {0};
    TIM_IC_InitTypeDef input_capture = {0};

    __HAL_RCC_TIM2_CLK_ENABLE();

    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 0;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 0xFFFFFFFF;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
    {
        Error_Handler();
    }

    slave_config.SlaveMode = TIM_SLAVEMODE_EXTERNAL1;
    slave_config.InputTrigger = TIM_TS_TI2FP2;
    slave_config.TriggerPolarity = TIM_TRIGGERPOLARITY_RISING;
    slave_config.TriggerFilter = 0;

    if (HAL_TIM_SlaveConfigSynchro(&htim2,
                                   &slave_config) != HAL_OK)
    {
        Error_Handler();
    }

    input_capture.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
    input_capture.ICSelection = TIM_ICSELECTION_DIRECTTI;
    input_capture.ICPrescaler = TIM_ICPSC_DIV1;
    input_capture.ICFilter = 0;

    if (HAL_TIM_IC_ConfigChannel(&htim2,
                                 &input_capture,
                                 TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* TIM4: 100 ms periodic interrupt */
static void MX_TIM4_Init(void)
{
    TIM_ClockConfigTypeDef clock_config = {0};
    TIM_MasterConfigTypeDef master_config = {0};

    __HAL_RCC_TIM4_CLK_ENABLE();

    htim4.Instance = TIM4;
    htim4.Init.Prescaler = 8399;
    htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim4.Init.Period = 999;
    htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
    {
        Error_Handler();
    }

    clock_config.ClockSource = TIM_CLOCKSOURCE_INTERNAL;

    if (HAL_TIM_ConfigClockSource(&htim4,
                                  &clock_config) != HAL_OK)
    {
        Error_Handler();
    }

    master_config.MasterOutputTrigger = TIM_TRGO_RESET;
    master_config.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

    if (HAL_TIMEx_MasterConfigSynchronization(
            &htim4, &master_config) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_NVIC_SetPriority(TIM4_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);
}

/* GPIO initialization */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Initial output levels */
    HAL_GPIO_WritePin(GPIOA,
                      GREEN_LED_PIN | RED_LED_PIN,
                      GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIOB,
                      LCD_RS_PIN | LCD_EN_PIN |
                      LCD_D4_PIN | LCD_D5_PIN |
                      LCD_D6_PIN | LCD_D7_PIN |
                      BUZZER_PIN,
                      GPIO_PIN_RESET);

    /* PA1 = TIM2_CH2, Alternate Function 1 */
    GPIO_InitStruct.Pin = GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* LEDs */
    GPIO_InitStruct.Pin = GREEN_LED_PIN | RED_LED_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* LCD and buzzer outputs */
    GPIO_InitStruct.Pin =
        LCD_RS_PIN | LCD_EN_PIN |
        LCD_D4_PIN | LCD_D5_PIN |
        LCD_D6_PIN | LCD_D7_PIN |
        BUZZER_PIN;

    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/* TIM4 interrupt callback: main loop consumes this event. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4)
    {
        timer_tick_pending = 1U;
    }
}

/* Calculate speed and distance from the elapsed measurement window. */
static void Vehicle_Update(uint32_t pulse_difference,
                           uint32_t interval_ms,
                           uint32_t no_pulse_ms)
{
    total_pulses += pulse_difference;

    float revolutions =
        pulse_difference / PULSES_PER_REV;

    float distance_m =
        revolutions * WHEEL_CIRCUMFERENCE_M;

    distance_km += distance_m / 1000.0f;

    vehicle_stopped = (no_pulse_ms >= 1000U);
    vehicle_speed = (vehicle_stopped || (interval_ms == 0U)) ?
                    0.0f : (distance_m * 3600.0f / (float)interval_ms);

    if ((vehicle_speed > OVERSPEED_LIMIT_KMH) ||
        (abs_warning_ms > 0U))
    {
        HAL_GPIO_WritePin(GPIOA, RED_LED_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GREEN_LED_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, BUZZER_PIN, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(GPIOA, RED_LED_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GREEN_LED_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, BUZZER_PIN, GPIO_PIN_RESET);
    }
}

/* LCD enable pulse */
void LCD_Enable(void)
{
    HAL_GPIO_WritePin(LCD_EN_PORT, LCD_EN_PIN, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(LCD_EN_PORT, LCD_EN_PIN, GPIO_PIN_RESET);
    HAL_Delay(1);
}

/* Send four bits to LCD */
void LCD_SendNibble(uint8_t nibble)
{
    HAL_GPIO_WritePin(LCD_D4_PORT, LCD_D4_PIN,
        (nibble & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    HAL_GPIO_WritePin(LCD_D5_PORT, LCD_D5_PIN,
        (nibble & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    HAL_GPIO_WritePin(LCD_D6_PORT, LCD_D6_PIN,
        (nibble & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    HAL_GPIO_WritePin(LCD_D7_PORT, LCD_D7_PIN,
        (nibble & 0x08) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    LCD_Enable();
}

/* LCD command */
void LCD_Command(uint8_t command)
{
    HAL_GPIO_WritePin(LCD_RS_PORT, LCD_RS_PIN, GPIO_PIN_RESET);

    LCD_SendNibble(command >> 4);
    LCD_SendNibble(command & 0x0F);

    HAL_Delay(2);
}

/* LCD data */
void LCD_Data(uint8_t data)
{
    HAL_GPIO_WritePin(LCD_RS_PORT, LCD_RS_PIN, GPIO_PIN_SET);

    LCD_SendNibble(data >> 4);
    LCD_SendNibble(data & 0x0F);
}

/* LCD initialization */
void LCD_Init(void)
{
    HAL_Delay(50);

    HAL_GPIO_WritePin(LCD_RS_PORT, LCD_RS_PIN, GPIO_PIN_RESET);

    LCD_SendNibble(0x03);
    HAL_Delay(5);

    LCD_SendNibble(0x03);
    HAL_Delay(1);

    LCD_SendNibble(0x03);
    LCD_SendNibble(0x02);

    LCD_Command(0x28);
    LCD_Command(0x0C);
    LCD_Command(0x06);
    LCD_Command(0x01);

    HAL_Delay(2);
}

/* LCD string */
void LCD_String(const char *str)
{
    while (*str)
    {
        LCD_Data((uint8_t)*str);
        str++;
    }
}

/* Set LCD cursor */
void LCD_SetCursor(uint8_t row, uint8_t col)
{
    uint8_t address;

    address = (row == 0) ? 0x80 : 0xC0;
    address += col;

    LCD_Command(address);
}

/* Write one padded row so old characters cannot remain on the LCD. */
static void LCD_WriteLine(uint8_t row, const char *text)
{
    uint8_t col = 0U;

    LCD_SetCursor(row, 0U);

    while ((*text != '\0') && (col < 16U))
    {
        LCD_Data((uint8_t)*text++);
        col++;
    }

    while (col < 16U)
    {
        LCD_Data(' ');
        col++;
    }
}

/* Display speed, odometer, stop status, or wheel-lock warning. */
void LCD_Display(void)
{
    char line[17];

    uint32_t speed_tenths;

    if (vehicle_speed < 0.0f)
        speed_tenths = 0;
    else if (vehicle_speed >= 9999.9f)
        speed_tenths = 99999;
    else
        speed_tenths = (uint32_t)(vehicle_speed * 10.0f + 0.5f);

    uint32_t speed_whole = speed_tenths / 10;
    uint32_t speed_decimal = speed_tenths % 10;

    if (abs_warning_ms > 0U)
    {
        LCD_WriteLine(0U, "ABS WARNING!");
        LCD_WriteLine(1U, "WHEEL LOCK");
        return;
    }

    LCD_SetCursor(0, 0);

    snprintf(line, sizeof(line),
             "SPEED:%4lu.%1lukm/h",
             (unsigned long)speed_whole,
             (unsigned long)speed_decimal);

    LCD_WriteLine(0U, line);

    if (vehicle_stopped)
    {
        LCD_WriteLine(1U, "STATUS: STOP");
        return;
    }

    /* Distance shown to 3 decimal places */
    uint64_t distance_thousandths;

    if (distance_km < 0.0f)
        distance_thousandths = 0;
    else if (distance_km >= 999999.999f)
        distance_thousandths = 999999999ULL;
    else
        distance_thousandths =
            (uint64_t)(distance_km * 1000.0f + 0.5f);

    uint32_t distance_whole =
        (uint32_t)(distance_thousandths / 1000);

    uint32_t distance_decimal =
        (uint32_t)(distance_thousandths % 1000);

    snprintf(line, sizeof(line),
             "ODO:%6lu.%03lukm",
             (unsigned long)distance_whole,
             (unsigned long)distance_decimal);

    LCD_WriteLine(1U, line);
}

/* Error handler */
void Error_Handler(void)
{
    while (1)
    {
        HAL_GPIO_TogglePin(GPIOA, RED_LED_PIN);
        HAL_Delay(200);
    }
}
