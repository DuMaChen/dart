#include "force_sensor_app.h"
#include "force_sensor_config.h"
#include "ads1220.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

static SPI_HandleTypeDef *app_spi;
static UART_HandleTypeDef *app_uart;
static uint8_t adc_ready;
static uint32_t retry_tick;
static uint32_t sample_sequence;

static void send_text(const char *text)
{
    (void)HAL_UART_Transmit(app_uart, (uint8_t *)text,
                           (uint16_t)strlen(text), 100U);
}

void ForceSensor_Init(SPI_HandleTypeDef *spi, UART_HandleTypeDef *uart)
{
    app_spi = spi;
    app_uart = uart;
    sample_sequence = 0U;
    send_text("# force_sensor: 115200 8N1, FireWater, 20 SPS, gain 32\r\n");
#if FORCE_CALIBRATION_ENABLED
    send_text("# channels: raw, input_mV, mass_kg, force_N, sample_ms, seq\r\n");
#else
    send_text("# UNCALIBRATED: channels raw, input_mV, sample_ms, seq\r\n");
#endif
    adc_ready = (ADS1220_Init(app_spi) == HAL_OK);
    retry_tick = HAL_GetTick();
    if (!adc_ready) { send_text("# ERROR: ADC init/readback failed; check 5V/3V3/SPI/CS\r\n"); }
}

void ForceSensor_Process(void)
{
    if (!adc_ready)
    {
        if ((HAL_GetTick() - retry_tick) >= 1000U)
        {
            adc_ready = (ADS1220_Init(app_spi) == HAL_OK);
            retry_tick = HAL_GetTick();
            if (!adc_ready) { send_text("# ERROR: ADC initialization failed\r\n"); }
        }
        HAL_Delay(1);
        return;
    }

    int32_t raw;
    uint32_t sample_ms;
    HAL_StatusTypeDef status = ADS1220_Read(&raw, &sample_ms, 300U);
    if (status != HAL_OK)
    {
        send_text("# ERROR: ADC read/DRDY timeout; check PB0 and ADC power\r\n");
        adc_ready = 0;
        retry_tick = HAL_GetTick();
        return;
    }
    uint32_t seq = sample_sequence++;
    if ((raw == 8388607) || (raw == -8388608))
    {
        send_text("# ERROR: ADC saturated; check sensor wiring/reference/gain\r\n");
        return;
    }

    float mv = (float)raw * FORCE_REFERENCE_MV / (8388608.0f * ADS1220_GAIN);
    char line[128];
    int length;
#if FORCE_CALIBRATION_ENABLED
    float span = FORCE_CAL_RAW - FORCE_ZERO_RAW;
    if ((fabsf(span) < 1.0f) || (FORCE_CAL_MASS_KG <= 0.0f) ||
        (FORCE_CAL_MASS_KG > 50.0f))
    {
        send_text("# ERROR: invalid calibration constants\r\n");
        HAL_Delay(1000);
        return;
    }
    float kg = ((float)raw - FORCE_ZERO_RAW) * FORCE_CAL_MASS_KG / span;
    length = snprintf(line, sizeof(line), "d:%ld,%.6f,%.4f,%.3f,%" PRIu32 ",%" PRIu32 "\n",
                      (long)raw, (double)mv, (double)kg, (double)(kg * 9.80665f),
                      sample_ms, seq);
#else
    length = snprintf(line, sizeof(line), "d:%ld,%.6f,%" PRIu32 ",%" PRIu32 "\n",
                      (long)raw, (double)mv, sample_ms, seq);
#endif
    if ((length > 0) && ((size_t)length < sizeof(line)))
    {
        (void)HAL_UART_Transmit(app_uart, (uint8_t *)line, (uint16_t)length, 100U);
    }
}
