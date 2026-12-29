/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : PID tinggi air 15 cm | Uji pengisian dengan pengawasan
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
#include "adc.h"
#include "tim.h"
#include "gpio.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdint.h>
/* USER CODE END Includes */
/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* Nilai sensorStatus dapat dilihat di Live Expressions. */
typedef enum {
    DIST_OK = 0,
    ECHO_ALREADY_HIGH = 1,
    ECHO_NO_RISE = 2,
    ECHO_NO_FALL = 3,
    DIST_TOO_CLOSE = 4,
    DIST_TOO_FAR = 5,
    TIMEBASE_ERROR = 6,
    NOT_SAMPLED = 7
} DistanceStatus;
/* USER CODE END PTD */
/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* PID Water Level | STM32F411CEU6 | LCD paralel | HC-SR04
 * V2, kalibrasi sementara untuk posisi sensor dan selang yang tetap.
 * Tinggi acuan cm        3.0    5.0    7.0
 * LCD versi sebelumnya   4.7    5.6    8.0
 * D perkiraan cm         8.688  7.704  4.920
 * Invers rumus sebelumnya, bukan data mentah baru:
 * D = 13.2 - 0.96*L jika L <= 5, D = 8.4 - 1.16*(L-5) jika L > 5.
 * Angka LCD dibulatkan, sehingga hasil kalibrasi juga perkiraan.
 * Di bawah 3 cm gunakan titik kosong lama. Di atas 7 cm hanya estimasi.
 * Validasi pada tinggi lain sebelum pengisian, misalnya 4 cm.
 */
#define TANK_HEIGHT_CM        15.0f
#define EMPTY_DISTANCE_CM     13.2f
#define DIST_AT_3_CM           8.688f
#define DIST_AT_5_CM           7.704f
#define DIST_AT_7_CM           4.920f
#define TOP_MARGIN_CM          3.0f
#define SENSOR_CLEARANCE_CM    3.0f
#define MIN_ECHO_CM            2.0f
#define EMPTY_TOLERANCE_CM     1.0f
#define SETPOINT_MIN_CM        2.0f
#define SETPOINT_MAX_CM        7.0f  /* Batas tertinggi data uji baru. */
/* UJI PID DENGAN POMPA AKTIF. Hubungkan hanya setelah uji tanpa adaptor.
 * LCD paralel, PA0 target, PB6 TRIG, PB7 ECHO melalui pembagi.
 * ENA dari PA7 TIM3_CH2 (jumper ENA lepas), IN1 PB0, IN2 PB1.
 * Jaga suplai dan elektronik tetap kering. Awasi sumber air dan tabung.
 * Program tidak mendeteksi sumber kosong, arus motor, kebocoran,
 * penyumbatan, sifon atau semua kemungkinan sensor salah baca.
 * Jika ada gangguan, putuskan daya motor. Jangan uji berbeban di debugger.
 *
 * 1. Saat mulai atau setelah sensor gagal, putar PA0 ke minimum 1 detik.
 * 2. SIAP - OFF mengizinkan start. Naikkan target perlahan dari minimum.
 *    Begitu AUTO aktif, pompa dapat menyala jika L lebih rendah dari T.
 * 3. Kembali ke minimum untuk berhenti dan keluar dari mode otomatis.
 *    Jika level turun lagi saat AUTO, pompa dapat mengisi kembali.
 * 4. Jika TERKUNCI, matikan adaptor dan periksa alat sebelum reset.
 *    Untuk reset, putar ke minimum dan tekan NRST tanpa daya motor.
 * L dan T dalam cm. D pada SIAP menunjukkan jarak sensor ke air.
 * PID menunjukkan permintaan kontrol. PWM menunjukkan duty aktual.
 * P adalah perintah saat LCD diperbarui, bukan pembacaan arus/debit.
 */
#define ADC_AT_MAX           3957U
#define ADC_STOP              600U
#define ADC_START             800U
#define SAMPLE_MS             200U
#define ECHO_TIMEOUT_US     30000U
#define PWM_MIN_PERCENT       70U
#define TEST_BUDGET_MS 30000U
#define NO_RISE_MS           4000U
#define MIN_RISE_CM             0.2f
#define RESTART_CM              0.4f
#define STOP_BAND_CM            0.10f
/* USER CODE END PD */
/* USER CODE BEGIN PV */
typedef enum { NEED_MIN, PID_READY, AUTO_FILL, LOCK_NO_RISE, LOCK_TIME, LOCK_SENSOR } ControlState;
static ControlState state = NEED_MIN;
static uint8_t outputsReady, lowCount, upCount, filling, havePrevious;
static uint32_t lastTime, riseMs;
static uint8_t badCount, goodCount, paused;
static uint32_t faultCode;
static float previousLevel, progressLevel;
static char lcdBuffer[32];
volatile float Kp = 12.0f, Ki = 0.8f, Kd = 2.0f;
volatile float distance = -1.0f, waterLevel = -1.0f, setpoint = -1.0f;
volatile uint32_t adcValue, adcOK, echoUs, sensorStatus = NOT_SAMPLED;
volatile uint32_t sampleCount, fillTimeMs, pwmApplied;
volatile float error, integral, derivative, pidOutput;
/* USER CODE END PV */
void SystemClock_Config(void);
/* USER CODE BEGIN 0 */
static void Uji_C13_Mulai(void)
{
    GPIO_InitTypeDef led = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    led.Pin = GPIO_PIN_13;
    led.Mode = GPIO_MODE_OUTPUT_PP;
    led.Pull = GPIO_NOPULL;
    led.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &led);
}
/* Pin menurut proyek PID_Water_Level. PA13 dan PA14 tetap untuk ST-LINK. */
static void Setup_IO(void)
{
    GPIO_InitTypeDef pin = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /* PB0/PB1 arah pompa, PB6 TRIG. Pastikan mati saat mulai. */
    pin.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_6;
    HAL_GPIO_WritePin(GPIOB, pin.Pin, GPIO_PIN_RESET);
    pin.Mode = GPIO_MODE_OUTPUT_PP;
    pin.Pull = GPIO_NOPULL;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &pin);
    pin.Pin = GPIO_PIN_7;              /* ECHO setelah pembagi tegangan */
    pin.Mode = GPIO_MODE_INPUT;
    pin.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOB, &pin);
    pin.Pin = GPIO_PIN_0;              /* potensiometer target, ADC1_IN0 */
    pin.Mode = GPIO_MODE_ANALOG;
    pin.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &pin);
    pin.Pin = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
              GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6;
    HAL_GPIO_WritePin(GPIOA, pin.Pin, GPIO_PIN_RESET);
    pin.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOA, &pin);
    pin.Pin = GPIO_PIN_7;              /* TIM3_CH2, PWM ke ENA */
    pin.Pull = GPIO_PULLDOWN;
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA, &pin);
}
static float Clamp(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}
/* TIM2 untuk LCD. TIM3 PWM kontinu aktif tinggi di PA7. */
static void Setup_Timers(void)
{
    if (HAL_RCC_GetPCLK1Freq() != 16000000U)
    {
        Error_Handler();
    }
    __HAL_TIM_SET_PRESCALER(&htim2, 15U);
    __HAL_TIM_SET_AUTORELOAD(&htim2, 0xFFFFFFFFU);
    htim2.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
    {
        Error_Handler();
    }
    htim3.Instance->CCER = 0U;
   htim3.Instance->CR1 = 0U;
   htim3.Instance->SMCR = 0U;
   htim3.Instance->DIER = 0U;
   htim3.Instance->PSC = 15U;
   htim3.Instance->ARR = 999U;
   htim3.Instance->CCMR1 = TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2M_2;
   htim3.Instance->CCR2 = 0U;
   htim3.Instance->EGR = TIM_EGR_UG;
   htim3.Instance->SR = 0U;
   htim3.Instance->CCER = TIM_CCER_CC2E;
   htim3.Instance->CR1 = TIM_CR1_CEN;
   outputsReady = 1U;
}
static uint32_t Micros(void)
{
    return (uint32_t)__HAL_TIM_GET_COUNTER(&htim2);
}
static void Delay_us(uint32_t us)
{
    uint32_t t = Micros();
    uint32_t ms = HAL_GetTick();
    while ((uint32_t)(Micros() - t) < us)
    {
        /* Semua pemanggilan fungsi ini paling lama 50 us. */
        if ((uint32_t)(HAL_GetTick() - ms) > 3U)
        {
            Error_Handler();
        }
    }
}
/* Tangkap kedua sisi pulsa tanpa menunggu selamanya. */
static DistanceStatus Read_Distance(void)
{
    uint32_t t, ms, width;
    distance = -1.0f;
    echoUs = 0U;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    Delay_us(3U);
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET)
        return ECHO_ALREADY_HIGH;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    Delay_us(12U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    t = Micros();
    ms = HAL_GetTick();
    while (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET)
    {
        if ((uint32_t)(Micros() - t) >= ECHO_TIMEOUT_US)
            return ECHO_NO_RISE;
        if ((uint32_t)(HAL_GetTick() - ms) > 35U)
            return TIMEBASE_ERROR;
    }
    t = Micros();
    ms = HAL_GetTick();
    while (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET)
    {
        if ((uint32_t)(Micros() - t) >= ECHO_TIMEOUT_US)
            return ECHO_NO_FALL;
        if ((uint32_t)(HAL_GetTick() - ms) > 35U)
            return TIMEBASE_ERROR;
    }
    width = (uint32_t)(Micros() - t);
    echoUs = width;
    distance = (float)width * 0.01715f;
    if (distance < MIN_ECHO_CM) return DIST_TOO_CLOSE;
    if (distance > EMPTY_DISTANCE_CM + EMPTY_TOLERANCE_CM) return DIST_TOO_FAR;
    return DIST_OK;
}
/* Interpolasi bertahap. D mentah tetap dipakai untuk batas aman. */
static float TinggiTerkalibrasi(float d)
{
    float h;
    if (d >= DIST_AT_3_CM)
        h = 3.0f * (EMPTY_DISTANCE_CM - d) / (EMPTY_DISTANCE_CM - DIST_AT_3_CM);
    else if (d >= DIST_AT_5_CM)
        h = 3.0f + 2.0f * (DIST_AT_3_CM - d) / (DIST_AT_3_CM - DIST_AT_5_CM);
    else
        h = 5.0f + 2.0f * (DIST_AT_5_CM - d) / (DIST_AT_5_CM - DIST_AT_7_CM);
    return Clamp(h, 0.0f, TANK_HEIGHT_CM);
}
static uint8_t filterCount;
static float older, recent;
static float Filtered_Level(float d)
{
    if (filterCount == 0U) older = recent = d;
    if (filterCount < 3U) ++filterCount;
    float lo = older < recent ? older : recent;
    float hi = older > recent ? older : recent;
    older = recent;
    recent = d;
    return TinggiTerkalibrasi(Clamp(d, lo, hi));
}
/* LCD 16x2 paralel. RS=PA1, E=PA2, D4..D7=PA3..PA6, RW ke GND. */
static void LCD_Nibble(uint8_t value)
{
    for (uint32_t i = 0U; i < 4U; ++i)
    {
        HAL_GPIO_WritePin(GPIOA, (uint16_t)(GPIO_PIN_3 << i),
                          (value & (1U << i)) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);
    Delay_us(2U);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);
    Delay_us(50U);
}
static void LCD_Byte(uint8_t data, uint8_t rs)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, rs ? GPIO_PIN_SET : GPIO_PIN_RESET);
    LCD_Nibble(data >> 4);
    LCD_Nibble(data & 0x0FU);
}
static void LCD_Init(void)
{
    HAL_Delay(50U);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1 | GPIO_PIN_2, GPIO_PIN_RESET);
    LCD_Nibble(3U);
    HAL_Delay(5U);
    LCD_Nibble(3U);
    HAL_Delay(1U);
    LCD_Nibble(3U);
    HAL_Delay(1U);
    LCD_Nibble(2U);
    LCD_Byte(0x28U, 0U);
    LCD_Byte(0x08U, 0U);
    LCD_Byte(0x01U, 0U);
    HAL_Delay(3U);
    LCD_Byte(0x06U, 0U);
    LCD_Byte(0x0CU, 0U);
}
/* Selalu timpa 16 kolom agar digit bekas tidak tertinggal. */
static void LCD_Line(uint8_t row, const char *text)
{
    LCD_Byte(row ? 0xC0U : 0x80U, 0U);
    for (uint32_t i = 0U; i < 16U; ++i)
    {
        uint8_t ch = (*text == '\0') ? (uint8_t)' ' : (uint8_t)*text++;
        LCD_Byte(ch, 1U);
    }
}
static uint8_t Read_Knob(void)
{
    if (HAL_ADC_Start(&hadc1) != HAL_OK) return 0U;
    if (HAL_ADC_PollForConversion(&hadc1, 10U) != HAL_OK)
    {
        (void)HAL_ADC_Stop(&hadc1);
        return 0U;
    }
    adcValue = HAL_ADC_GetValue(&hadc1);
    return HAL_ADC_Stop(&hadc1) == HAL_OK && adcValue <= 4095U;
}
/* PWM kontinu, batas waktu diperiksa setiap sampel. */
static void Motor_Off(void)
{
    htim3.Instance->CCR2 = 0U;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);
    pwmApplied = 0U;
}
static void Motor_PWM(uint32_t duty)
{
    if (duty > 100U) duty = 100U;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
    htim3.Instance->CCR2 = duty * 10U;
    pwmApplied = duty;
}
static void Reset_PID(void)
{
    Motor_Off();
    filling = 0U;
    havePrevious = 0U;
    derivative = integral = error = pidOutput = 0.0f;
}
static uint8_t Is_Locked(void)
{
    return state == LOCK_NO_RISE || state == LOCK_TIME || state == LOCK_SENSOR;
}
static void Disarm(void)
{
    Reset_PID();
    if (!Is_Locked()) state = NEED_MIN;
    lowCount = upCount = 0U;
}
static void Control(uint32_t elapsed)
{
    if (pwmApplied != 0U) {
       fillTimeMs += elapsed;
       riseMs += elapsed;
   }
   if (fillTimeMs >= TEST_BUDGET_MS && !Is_Locked()) state = LOCK_TIME;
    if (Is_Locked()) { Disarm(); return; }

    /* Hard safety limits: never automatically resume after these. */
    if (elapsed > 2U * SAMPLE_MS || sensorStatus == TIMEBASE_ERROR ||
        sensorStatus == DIST_TOO_CLOSE ||
        (distance >= 0.0f && distance <= SENSOR_CLEARANCE_CM) ||
        waterLevel >= TANK_HEIGHT_CM - TOP_MARGIN_CM)
    {
        faultCode = elapsed > 2U * SAMPLE_MS ? 9U : 
                    sensorStatus != DIST_OK ? sensorStatus : 10U;
        state = LOCK_SENSOR;
        Disarm();
        return;
    }

    /* A valid manual stop always takes priority. */
    if (adcOK && adcValue <= ADC_STOP)
    {
        paused = badCount = goodCount = 0U;
        if (sensorStatus != DIST_OK) { Disarm(); return; }
    }

    if (!adcOK || sensorStatus != DIST_OK)
    {
        faultCode = !adcOK ? 8U : sensorStatus;
        Motor_Off();
        havePrevious = 0U;
        derivative = 0.0f;
        goodCount = 0U;
        lowCount = upCount = 0U;
        if (state != AUTO_FILL) { Disarm(); return; }
        paused = 1U;
        if (++badCount >= 3U)
        {
            state = LOCK_SENSOR;
            Disarm();
        }
        return;
    }

    badCount = 0U;
    if (paused)
    {
        Motor_Off();
        if (++goodCount < 3U) return;
        paused = goodCount = 0U;
    }
    if (adcValue <= ADC_STOP)
    {
        Reset_PID();
        upCount = 0U;
        if (state == AUTO_FILL) state = NEED_MIN;
        if (lowCount < 6U) ++lowCount;
        if (lowCount >= 6U) state = PID_READY;
        return;
    }
    lowCount = 0U;
    if (state == PID_READY)
    {
        if (adcValue < ADC_START) upCount = 0U;
        else if (++upCount >= 5U) state = AUTO_FILL;
    }
    if (state != AUTO_FILL)
    {
        Reset_PID();
        return;
    }
    float e = setpoint - waterLevel;
    /* Hentikan pula jika satu sampel mentah sudah mencapai target. */
    if (e <= STOP_BAND_CM || (!filling && e < RESTART_CM) ||
        setpoint - TinggiTerkalibrasi(distance) <= STOP_BAND_CM)
    {
        Reset_PID();
        error = e;
        return;
    }
    if (!filling)
    {
        filling = 1U;
        progressLevel = waterLevel;
        riseMs = 0U;
    }
    if (waterLevel >= progressLevel + MIN_RISE_CM)
    {
        progressLevel = waterLevel;
        riseMs = 0U;
    }
    if (riseMs >= NO_RISE_MS || fillTimeMs >= TEST_BUDGET_MS) {
       state = riseMs >= NO_RISE_MS ? LOCK_NO_RISE : LOCK_TIME;
       Disarm();
       return;
   }
   float dt = (float)elapsed * 0.001f;
    error = e;
    if (havePrevious)
    {
        float rate = (previousLevel - waterLevel) / dt;
        derivative += dt / (0.5f + dt) * (rate - derivative);
    }
    previousLevel = waterLevel;
    havePrevious = 1U;
    float pd = Kp * e + Kd * derivative;
    if (Ki > 0.0f)
    {
        float bound = Clamp(100.0f - pd, 0.0f, 100.0f) / Ki;
        integral = Clamp(integral + e * dt, 0.0f, bound);
    }
    else integral = 0.0f;
    pidOutput = Clamp(pd + Ki * integral, 0.0f, 100.0f);
    uint32_t duty = (uint32_t)(PWM_MIN_PERCENT + (100.0f - PWM_MIN_PERCENT) * pidOutput / 100.0f + 0.5f);
   Motor_PWM(duty);
}
static void Show_Status(void)
{
    if (Is_Locked())
    {
    	if (state == LOCK_SENSOR)
        {
            snprintf(lcdBuffer, sizeof lcdBuffer, "FAULT E%u", (unsigned int)faultCode);
            LCD_Line(0U, lcdBuffer);
        }
        else LCD_Line(0U, state == LOCK_NO_RISE ? "AIR TIDAK NAIK" : "BATAS 30s ON");
        LCD_Line(1U, "TERKUNCI P:OFF");
        return;
    }
     if (paused)
    {
        snprintf(lcdBuffer, sizeof lcdBuffer, "CEK SENSOR E%u", (unsigned int)faultCode);
        LCD_Line(0U, lcdBuffer);
        LCD_Line(1U, "JEDA P:OFF");
        return;
    }
   if (!adcOK || sensorStatus != DIST_OK || distance <= SENSOR_CLEARANCE_CM ||
        waterLevel >= TANK_HEIGHT_CM - TOP_MARGIN_CM)
    {
        const char *msg = "BATAS ATAS";
        if (!adcOK) msg = "CEK POT / ADC";
        else switch (sensorStatus)
        {
            case ECHO_ALREADY_HIGH: msg = "E1 ECHO AWAL H"; break;
            case ECHO_NO_RISE: msg = "E2 ECHO LOW"; break;
            case ECHO_NO_FALL: msg = "E3 ECHO HIGH"; break;
            case DIST_TOO_CLOSE: msg = "E4 JARAK DEKAT"; break;
            case DIST_TOO_FAR: msg = "E5 JARAK JAUH"; break;
            case DIST_OK: break;
            default: msg = "E6 TIMER"; break;
        }
        LCD_Line(0U, msg);
        LCD_Line(1U, "P:OFF  KE MIN");
        return;
    }
    unsigned int l = (unsigned int)(10.0f * waterLevel + 0.5f);
    unsigned int t = (unsigned int)(10.0f * setpoint + 0.5f);
    snprintf(lcdBuffer, sizeof lcdBuffer, "L:%2u.%u T:%2u.%u cm",
             l / 10U, l % 10U, t / 10U, t % 10U);
    LCD_Line(0U, lcdBuffer);
    if (state == NEED_MIN) LCD_Line(1U, "KE MIN  P:OFF");
    else if (state == PID_READY)
    {
        unsigned int d = (unsigned int)(10.0f * distance + 0.5f);
        snprintf(lcdBuffer, sizeof lcdBuffer, "SIAP OFF D:%u.%u",
                 d / 10U, d % 10U);
        LCD_Line(1U, lcdBuffer);
    }
    else
    {
        snprintf(lcdBuffer, sizeof lcdBuffer, "PID%3u%% PWM%3u%%",
                 (unsigned int)(pidOutput + 0.5f), (unsigned int)pwmApplied);
        LCD_Line(1U, lcdBuffer);
    }
}
static void Sample(uint32_t elapsed)
{
    adcOK = Read_Knob();
    float fraction = Clamp(((float)adcValue - (float)ADC_START) /
                        (float)(ADC_AT_MAX - ADC_START), 0.0f, 1.0f);
    setpoint = SETPOINT_MIN_CM + fraction * (SETPOINT_MAX_CM - SETPOINT_MIN_CM);
    sensorStatus = (uint32_t)Read_Distance();
    if (sensorStatus == DIST_OK) waterLevel = Filtered_Level(distance);
    else
    {
        filterCount = 0U;
        waterLevel = -1.0f;
    }
    Control(elapsed);
    Show_Status();
    ++sampleCount;
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13,
                      (sampleCount & 2U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
/* USER CODE END 0 */
/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  Uji_C13_Mulai();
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
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  Uji_C13_Mulai();
  Setup_IO();
  Setup_Timers();
  LCD_Init();
  LCD_Line(0U, "PID PWM V4 15CM");
  LCD_Line(1U, "PUTAR KE MIN");
  HAL_Delay(800U);
  lastTime = HAL_GetTick() - SAMPLE_MS;
  /* USER CODE END 2 */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = (uint32_t)(now - lastTime);
    if (elapsed >= SAMPLE_MS)
    {
        lastTime = now;
        Sample(elapsed);
    }
    HAL_Delay(1U);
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}
/* USER CODE BEGIN 4 */
/* USER CODE END 4 */
/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  if (outputsReady)
  {
      Motor_Off();
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
  }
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
  Error_Handler();
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
