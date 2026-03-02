#include "l9963_port.h"

#include "main.h"

extern SPI_HandleTypeDef hspi1;

#define L9963_CS_GPIO_Port L9963T_NCS_GPIO_OUT_GPIO_Port
#define L9963_CS_Pin       L9963T_NCS_GPIO_OUT_Pin

static uint8_t g_bne_mode = 0U;

void L9963_PORT_SetBneMode(uint8_t mode)
{
    g_bne_mode = mode;
}

uint8_t L9963_PORT_GetBneMode(void)
{
    return g_bne_mode;
}

static L9963E_IF_PinState L9963_PORT_GPIO_ReadPin(L9963E_IF_PINS pin)
{
    GPIO_PinState state = GPIO_PIN_RESET;

    switch (pin)
    {
        case L9963E_IF_CS:
            state = HAL_GPIO_ReadPin(L9963_CS_GPIO_Port, L9963_CS_Pin);
            break;
        case L9963E_IF_TXEN:
            state = HAL_GPIO_ReadPin(L9963T_TXEN_GPIO_OUT_GPIO_Port, L9963T_TXEN_GPIO_OUT_Pin);
            break;
        case L9963E_IF_BNE:
            state = HAL_GPIO_ReadPin(L9963T_BNE_GPIO_IN_GPIO_Port, L9963T_BNE_GPIO_IN_Pin);
            if (g_bne_mode == 1U)
            {
                state = (state == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
            }
            else if (g_bne_mode == 2U)
            {
                state = GPIO_PIN_SET;
            }
            break;
        case L9963E_IF_ISOFREQ:
            state = HAL_GPIO_ReadPin(L9963T_ISOFREQ_GPIO_OUT_GPIO_Port, L9963T_ISOFREQ_GPIO_OUT_Pin);
            break;
        case L9963E_IF_DIS:
            state = HAL_GPIO_ReadPin(L9963T_DIS_GPIO_INOUT_GPIO_Port, L9963T_DIS_GPIO_INOUT_Pin);
            break;
        default:
            state = GPIO_PIN_RESET;
            break;
    }

    return (state == GPIO_PIN_SET) ? L9963E_IF_GPIO_PIN_SET : L9963E_IF_GPIO_PIN_RESET;
}

static L9963E_StatusTypeDef L9963_PORT_GPIO_WritePin(L9963E_IF_PINS pin, L9963E_IF_PinState state)
{
    GPIO_PinState hal_state = (state == L9963E_IF_GPIO_PIN_SET) ? GPIO_PIN_SET : GPIO_PIN_RESET;

    switch (pin)
    {
        case L9963E_IF_CS:
            HAL_GPIO_WritePin(L9963_CS_GPIO_Port, L9963_CS_Pin, hal_state);
            break;
        case L9963E_IF_TXEN:
            HAL_GPIO_WritePin(L9963T_TXEN_GPIO_OUT_GPIO_Port, L9963T_TXEN_GPIO_OUT_Pin, hal_state);
            break;
        case L9963E_IF_BNE:
            HAL_GPIO_WritePin(L9963T_BNE_GPIO_IN_GPIO_Port, L9963T_BNE_GPIO_IN_Pin, hal_state);
            break;
        case L9963E_IF_ISOFREQ:
            HAL_GPIO_WritePin(L9963T_ISOFREQ_GPIO_OUT_GPIO_Port, L9963T_ISOFREQ_GPIO_OUT_Pin, hal_state);
            break;
        case L9963E_IF_DIS:
            HAL_GPIO_WritePin(L9963T_DIS_GPIO_INOUT_GPIO_Port, L9963T_DIS_GPIO_INOUT_Pin, hal_state);
            break;
        default:
            return L9963E_ERROR;
    }

    return L9963E_OK;
}

static L9963E_StatusTypeDef L9963_PORT_SPI_Receive(uint8_t *data, uint8_t size, uint8_t timeout_ms)
{
    HAL_StatusTypeDef st = HAL_SPI_Receive(&hspi1, data, size, timeout_ms);

    if (st == HAL_OK)
    {
        return L9963E_OK;
    }
    if (st == HAL_TIMEOUT)
    {
        return L9963E_TIMEOUT;
    }
    return L9963E_ERROR;
}

static L9963E_StatusTypeDef L9963_PORT_SPI_Transmit(uint8_t *data, uint8_t size, uint8_t timeout_ms)
{
    HAL_StatusTypeDef st = HAL_SPI_Transmit(&hspi1, data, size, timeout_ms);

    if (st == HAL_OK)
    {
        return L9963E_OK;
    }
    if (st == HAL_TIMEOUT)
    {
        return L9963E_TIMEOUT;
    }
    return L9963E_ERROR;
}

static uint32_t L9963_PORT_GetTickMs(void)
{
    return HAL_GetTick();
}

static void L9963_PORT_DelayMs(uint32_t delay)
{
    HAL_Delay(delay);
}

L9963E_IfTypeDef L9963_PORT_BuildInterface(void)
{
    L9963E_IfTypeDef interface = {
        .L9963E_IF_GPIO_ReadPin = L9963_PORT_GPIO_ReadPin,
        .L9963E_IF_GPIO_WritePin = L9963_PORT_GPIO_WritePin,
        .L9963E_IF_SPI_Receive = L9963_PORT_SPI_Receive,
        .L9963E_IF_SPI_Transmit = L9963_PORT_SPI_Transmit,
        .L9963E_IF_GetTickMs = L9963_PORT_GetTickMs,
        .L9963E_IF_DelayMs = L9963_PORT_DelayMs,
    };

    return interface;
}

