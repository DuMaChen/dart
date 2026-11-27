#include "ads1220.h"
#include <string.h>

static SPI_HandleTypeDef *adc_spi;

static HAL_StatusTypeDef exchange(uint8_t *tx, uint8_t *rx, uint16_t size)
{
    HAL_GPIO_WritePin(ADS_CS_GPIO_Port, ADS_CS_Pin, GPIO_PIN_RESET);
    /* Also provides margin for the CS-to-first-clock setup time. */
    for (volatile uint32_t i = 0; i < 32U; ++i) { __NOP(); }
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(adc_spi, tx, rx, size, 20U);
    HAL_GPIO_WritePin(ADS_CS_GPIO_Port, ADS_CS_Pin, GPIO_PIN_SET);
    return status;
}

HAL_StatusTypeDef ADS1220_Init(SPI_HandleTypeDef *spi)
{
    if (spi == NULL) { return HAL_ERROR; }
    adc_spi = spi;
    uint8_t rx[5] = {0};
    uint8_t reset[] = {0x06};
    HAL_GPIO_WritePin(ADS_CS_GPIO_Port, ADS_CS_Pin, GPIO_PIN_SET);
    HAL_Delay(50);
    if (exchange(reset, rx, 1) != HAL_OK) { return HAL_ERROR; }
    HAL_Delay(2);

    /* WREG, four registers:
     * R0: AIN0-AIN1, gain 32, PGA enabled.
     * R1: 20 SPS, normal mode, continuous, temperature/burnout disabled.
     * R2: external REFP0/REFN0, 50/60 Hz rejection, IDAC disabled.
     * R3: IDAC routes disabled, dedicated DRDY output.
     */
    const uint8_t config[4] = {0x0A, 0x04, 0x50, 0x00};
    uint8_t write[] = {0x43, config[0], config[1], config[2], config[3]};
    if (exchange(write, rx, 5) != HAL_OK) { return HAL_ERROR; }
    uint8_t read[] = {0x23, 0xFF, 0xFF, 0xFF, 0xFF};
    if (exchange(read, rx, 5) != HAL_OK) { return HAL_ERROR; }
    if (memcmp(config, &rx[1], sizeof(config)) != 0) { return HAL_ERROR; }
    uint8_t start[] = {0x08};
    return exchange(start, rx, 1);
}

HAL_StatusTypeDef ADS1220_Read(int32_t *raw, uint32_t *sample_ms, uint32_t timeout_ms)
{
    if ((adc_spi == NULL) || (raw == NULL) || (sample_ms == NULL)) { return HAL_ERROR; }
    uint32_t start = HAL_GetTick();
    while (HAL_GPIO_ReadPin(ADS_DRDY_GPIO_Port, ADS_DRDY_Pin) != GPIO_PIN_RESET)
    {
        if ((HAL_GetTick() - start) >= timeout_ms) { return HAL_TIMEOUT; }
        HAL_Delay(1);
    }
    uint32_t ready_ms = HAL_GetTick();
    uint8_t tx[4] = {0x10, 0xFF, 0xFF, 0xFF};
    uint8_t rx[4] = {0};
    HAL_StatusTypeDef status = exchange(tx, rx, 4);
    if (status != HAL_OK) { return status; }
    uint32_t value = ((uint32_t)rx[1] << 16) |
                     ((uint32_t)rx[2] << 8) | rx[3];
    *raw = (int32_t)(value & 0x7FFFFFU);
    if ((value & 0x800000U) != 0U) { *raw -= 8388608; }
    *sample_ms = ready_ms;
    return HAL_OK;
}
