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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdarg.h>
#include <stdio.h>
#include "L9963E.h"
#include "l9963_port.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */
static void BMS_UartPrintf(const char *fmt, ...);
static const char *BMS_StatusName(L9963E_StatusTypeDef st);
static void BMS_TransceiverInit(void);
static HAL_StatusTypeDef BMS_L9963Init(void);
static HAL_StatusTypeDef BMS_ReadAll(void);
static void BMS_LogSnapshot(void);
static void BMS_DumpAllCellsRaw(void);
static HAL_StatusTypeDef BMS_ApplySpiConfig(uint32_t cpol, uint32_t cpha, uint32_t prescaler);
static HAL_StatusTypeDef BMS_AddressAndConfigure(void);
static HAL_StatusTypeDef BMS_AddressSweepDiagnostic(void);
static void BMS_WakeupBurst(uint8_t count, uint32_t delay_ms);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* Keep bms_1 pinout and port only BMS_LV master measurement flow. */
#define L9963_DEVICE_ID            0x1U
#define L9963_DEVICES_IN_CHAIN     1U
#define L9963_READ_PERIOD_MS       100U
#define L9963_CONV_TIMEOUT_MS      300U
#define L9963_DATA_READY_TIMEOUT_MS 80U
#define L9963_CS_GPIO_Port         L9963T_NCS_GPIO_OUT_GPIO_Port
#define L9963_CS_Pin               L9963T_NCS_GPIO_OUT_Pin
#define CELLS_N                    4U
#define GPIOS_N                    7U
#define ENABLED_CELLS_MASK         (L9963E_CELL1 | L9963E_CELL2 | L9963E_CELL3 | L9963E_CELL4)
#define BMS_DIAG_DUMP_CELLS14      0U
#define BMS_ADDR_SPI_CPOL          SPI_POLARITY_LOW
#define BMS_ADDR_SPI_CPHA          SPI_PHASE_2EDGE
#define BMS_ADDR_SPI_BR            SPI_BAUDRATEPRESCALER_128
#define BMS_ADDR_ISO_FREQ_SEL      0b00U
#define BMS_ADDR_IS_DUAL_RING      0U
#define BMS_ADDR_OUT_RES_TX_ISO    0U
#define BMS_ADDR_LOCK_ISOFREQ      0U

static L9963E_HandleTypeDef g_l9963;
static uint16_t g_cells[CELLS_N];
static uint16_t g_gpios[GPIOS_N];
static uint16_t g_vtot;
static uint32_t g_vsumbatt;
static uint8_t g_l9963_ready = 0U;

static void BMS_WakeupBurst(uint8_t count, uint32_t delay_ms)
{
  uint8_t i;

  for (i = 0U; i < count; i++)
  {
    (void)L9963E_DRV_wakeup(&g_l9963.drv_handle);
    HAL_Delay(delay_ms);
  }
}

static void BMS_UartPrintf(const char *fmt, ...)
{
  char msg[256];
  va_list args;
  int len;

  va_start(args, fmt);
  len = vsnprintf(msg, sizeof(msg), fmt, args);
  va_end(args);

  if (len <= 0)
  {
    return;
  }
  if (len >= (int)sizeof(msg))
  {
    len = (int)sizeof(msg) - 1;
  }
  (void)HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)len, 100);
}

static const char *BMS_StatusName(L9963E_StatusTypeDef st)
{
  switch (st)
  {
    case L9963E_OK: return "OK";
    case L9963E_TIMEOUT: return "TIMEOUT";
    case L9963E_CRC_ERROR: return "CRC_ERR";
    case L9963E_READBACK_ERROR: return "READBACK_ERR";
    default: return "ERROR";
  }
}

static void BMS_TransceiverInit(void)
{
  HAL_GPIO_WritePin(L9963_CS_GPIO_Port, L9963_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(L9963T_TXEN_GPIO_OUT_GPIO_Port, L9963T_TXEN_GPIO_OUT_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(L9963T_DIS_GPIO_INOUT_GPIO_Port, L9963T_DIS_GPIO_INOUT_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(L9963T_ISOFREQ_GPIO_OUT_GPIO_Port, L9963T_ISOFREQ_GPIO_OUT_Pin, GPIO_PIN_RESET);
  HAL_Delay(5);
}

static HAL_StatusTypeDef BMS_ApplySpiConfig(uint32_t cpol, uint32_t cpha, uint32_t prescaler)
{
  if (HAL_SPI_DeInit(&hspi1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  hspi1.Init.CLKPolarity = cpol;
  hspi1.Init.CLKPhase = cpha;
  hspi1.Init.BaudRatePrescaler = prescaler;

  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  return HAL_OK;
}

static HAL_StatusTypeDef BMS_AddressAndConfigure(void)
{
  uint32_t retry;
  L9963E_StatusTypeDef st;

  BMS_UartPrintf("[ADDR] start\r\n");

  /* Configure SPI first so L9963T can latch stable CPOL/CPHA conditions on wake. */
  if (BMS_ApplySpiConfig(BMS_ADDR_SPI_CPOL, BMS_ADDR_SPI_CPHA, BMS_ADDR_SPI_BR) != HAL_OK)
  {
    BMS_UartPrintf("[ADDR] fail spi_config\r\n");
    return HAL_ERROR;
  }
  HAL_Delay(1);

  HAL_GPIO_WritePin(L9963T_DIS_GPIO_INOUT_GPIO_Port, L9963T_DIS_GPIO_INOUT_Pin, GPIO_PIN_SET);
  HAL_Delay(2);
  HAL_GPIO_WritePin(L9963T_ISOFREQ_GPIO_OUT_GPIO_Port, L9963T_ISOFREQ_GPIO_OUT_Pin, GPIO_PIN_RESET);

  /* Sweep result indicates TXEN high at DIS falling edge is the valid latch state. */
  HAL_GPIO_WritePin(L9963T_TXEN_GPIO_OUT_GPIO_Port, L9963T_TXEN_GPIO_OUT_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(L9963T_DIS_GPIO_INOUT_GPIO_Port, L9963T_DIS_GPIO_INOUT_Pin, GPIO_PIN_RESET);
  HAL_Delay(1);
  HAL_GPIO_WritePin(L9963T_TXEN_GPIO_OUT_GPIO_Port, L9963T_TXEN_GPIO_OUT_Pin, GPIO_PIN_SET);
  L9963_PORT_SetBneMode(0U);
  HAL_Delay(5);

  for (retry = 0U; retry < 3U; retry++)
  {
    BMS_WakeupBurst(3U, 2U);
    HAL_Delay(20);
    st = L9963E_addressing_procedure(&g_l9963,
                                     BMS_ADDR_ISO_FREQ_SEL,
                                     BMS_ADDR_IS_DUAL_RING,
                                     BMS_ADDR_OUT_RES_TX_ISO,
                                     BMS_ADDR_LOCK_ISOFREQ);
    if (st == L9963E_OK)
    {
      BMS_UartPrintf("[ADDR] ok try=%lu\r\n", (unsigned long)(retry + 1U));
      return HAL_OK;
    }
    BMS_UartPrintf("[ADDR] fail try=%lu st=%u(%s) bne=%u\r\n",
                   (unsigned long)(retry + 1U),
                   (unsigned)st,
                   BMS_StatusName(st),
                   (unsigned)HAL_GPIO_ReadPin(L9963T_BNE_GPIO_IN_GPIO_Port, L9963T_BNE_GPIO_IN_Pin));
    HAL_Delay(10);
  }

  BMS_UartPrintf("[ADDR] fail exhausted\r\n");
  BMS_UartPrintf("[DIAG] start sweep\r\n");
  if (BMS_AddressSweepDiagnostic() == HAL_OK)
  {
    BMS_UartPrintf("[DIAG] sweep found working config\r\n");
    return HAL_OK;
  }
  BMS_UartPrintf("[DIAG] sweep fail\r\n");
  return HAL_ERROR;
}

static HAL_StatusTypeDef BMS_AddressSweepDiagnostic(void)
{
  static const uint32_t cpol_list[] = {SPI_POLARITY_LOW, SPI_POLARITY_HIGH};
  static const uint32_t cpha_list[] = {SPI_PHASE_1EDGE, SPI_PHASE_2EDGE};
  static const uint32_t br_list[] = {
      SPI_BAUDRATEPRESCALER_128,
      SPI_BAUDRATEPRESCALER_64,
      SPI_BAUDRATEPRESCALER_32};
  uint32_t attempt = 0U;
  uint32_t i_cpol;
  uint32_t i_cpha;
  uint32_t i_br;
  uint32_t bne_mode;
  uint32_t txen_latch_low;
  uint32_t isofreq_high;
  L9963E_StatusTypeDef st;

  for (isofreq_high = 0U; isofreq_high < 2U; isofreq_high++)
  {
    for (txen_latch_low = 0U; txen_latch_low < 2U; txen_latch_low++)
    {
      for (bne_mode = 0U; bne_mode < 3U; bne_mode++)
      {
        for (i_cpol = 0U; i_cpol < (sizeof(cpol_list) / sizeof(cpol_list[0])); i_cpol++)
        {
          for (i_cpha = 0U; i_cpha < (sizeof(cpha_list) / sizeof(cpha_list[0])); i_cpha++)
          {
            for (i_br = 0U; i_br < (sizeof(br_list) / sizeof(br_list[0])); i_br++)
            {
              attempt++;
              if (BMS_ApplySpiConfig(cpol_list[i_cpol], cpha_list[i_cpha], br_list[i_br]) != HAL_OK)
              {
                BMS_UartPrintf("[DIAG] #%lu spi_cfg_fail\r\n", (unsigned long)attempt);
                continue;
              }

              HAL_GPIO_WritePin(L9963T_DIS_GPIO_INOUT_GPIO_Port, L9963T_DIS_GPIO_INOUT_Pin, GPIO_PIN_SET);
              HAL_Delay(2);
              HAL_GPIO_WritePin(L9963T_ISOFREQ_GPIO_OUT_GPIO_Port, L9963T_ISOFREQ_GPIO_OUT_Pin,
                                isofreq_high ? GPIO_PIN_SET : GPIO_PIN_RESET);
              HAL_GPIO_WritePin(L9963T_TXEN_GPIO_OUT_GPIO_Port, L9963T_TXEN_GPIO_OUT_Pin,
                                txen_latch_low ? GPIO_PIN_RESET : GPIO_PIN_SET);
              HAL_GPIO_WritePin(L9963T_DIS_GPIO_INOUT_GPIO_Port, L9963T_DIS_GPIO_INOUT_Pin, GPIO_PIN_RESET);
              HAL_Delay(1);
              HAL_GPIO_WritePin(L9963T_TXEN_GPIO_OUT_GPIO_Port, L9963T_TXEN_GPIO_OUT_Pin, GPIO_PIN_SET);

              L9963_PORT_SetBneMode((uint8_t)bne_mode);
              HAL_Delay(5);
              BMS_WakeupBurst(3U, 2U);
              HAL_Delay(20);

              st = L9963E_addressing_procedure(&g_l9963,
                                               BMS_ADDR_ISO_FREQ_SEL,
                                               BMS_ADDR_IS_DUAL_RING,
                                               BMS_ADDR_OUT_RES_TX_ISO,
                                               BMS_ADDR_LOCK_ISOFREQ);
              if (st == L9963E_OK)
              {
                BMS_UartPrintf("[DIAG] #%lu OK CPOL=%lu CPHA=%lu BR=%lu BNE=%lu TXL=%lu ISO=%lu\r\n",
                               (unsigned long)attempt,
                               (unsigned long)i_cpol,
                               (unsigned long)i_cpha,
                               (unsigned long)i_br,
                               (unsigned long)bne_mode,
                               (unsigned long)txen_latch_low,
                               (unsigned long)isofreq_high);
                return HAL_OK;
              }

              BMS_UartPrintf("[DIAG] #%lu fail st=%u(%s) bne=%u CPOL=%lu CPHA=%lu BR=%lu BNE=%lu TXL=%lu ISO=%lu\r\n",
                             (unsigned long)attempt,
                             (unsigned)st,
                             BMS_StatusName(st),
                             (unsigned)HAL_GPIO_ReadPin(L9963T_BNE_GPIO_IN_GPIO_Port, L9963T_BNE_GPIO_IN_Pin),
                             (unsigned long)i_cpol,
                             (unsigned long)i_cpha,
                             (unsigned long)i_br,
                             (unsigned long)bne_mode,
                             (unsigned long)txen_latch_low,
                             (unsigned long)isofreq_high);
            }
          }
        }
      }
    }
  }

  return HAL_ERROR;
}

static HAL_StatusTypeDef BMS_L9963Init(void)
{
  L9963E_IfTypeDef interface = L9963_PORT_BuildInterface();
  L9963E_StatusTypeDef st;
  L9963E_RegisterUnionTypeDef gpio9_3_conf_reg = {.generic = L9963E_GPIO9_3_CONF_DEFAULT};
  L9963E_RegisterUnionTypeDef vcell_thresh_uv_ov_reg = {.generic = L9963E_VCELL_THRESH_UV_OV_DEFAULT};
  L9963E_RegisterUnionTypeDef vbat_sum_th_reg = {.generic = L9963E_VBATT_SUM_TH_DEFAULT};

  BMS_TransceiverInit();
  g_l9963_ready = 0U;
  BMS_UartPrintf("[INIT] start\r\n");

  st = L9963E_init(&g_l9963, interface, L9963_DEVICES_IN_CHAIN);
  if (st != L9963E_OK)
  {
    BMS_UartPrintf("[INIT][1] L9963E_init fail st=%u\r\n", (unsigned)st);
    return HAL_ERROR;
  }
  BMS_UartPrintf("[INIT][1] ok\r\n");

  if (BMS_AddressAndConfigure() != HAL_OK)
  {
    BMS_UartPrintf("[INIT][2] addressing fail\r\n");
    return HAL_ERROR;
  }
  BMS_UartPrintf("[INIT][2] ok\r\n");

  gpio9_3_conf_reg.GPIO9_3_CONF.GPIO7_CONFIG = 0U;
  gpio9_3_conf_reg.GPIO9_3_CONF.GPIO8_CONFIG = 0U;
  st = L9963E_DRV_reg_write(&g_l9963.drv_handle, L9963_DEVICE_ID, L9963E_GPIO9_3_CONF_ADDR, &gpio9_3_conf_reg, 10U);
  if (st != L9963E_OK)
  {
    BMS_UartPrintf("[INIT][3] GPIO9_3_CONF fail st=%u\r\n", (unsigned)st);
    return HAL_ERROR;
  }
  BMS_UartPrintf("[INIT][3] ok\r\n");

  vcell_thresh_uv_ov_reg.VCELL_THRESH_UV_OV.threshVcellOV = 0xFFU;
  st = L9963E_DRV_reg_write(&g_l9963.drv_handle, L9963_DEVICE_ID, L9963E_VCELL_THRESH_UV_OV_ADDR, &vcell_thresh_uv_ov_reg, 10U);
  if (st != L9963E_OK)
  {
    BMS_UartPrintf("[INIT][4] VCELL_THRESH fail st=%u\r\n", (unsigned)st);
    return HAL_ERROR;
  }
  BMS_UartPrintf("[INIT][4] ok\r\n");

  vbat_sum_th_reg.VBATT_SUM_TH.VBATT_SUM_OV_TH = 0xFFU;
  st = L9963E_DRV_reg_write(&g_l9963.drv_handle, L9963_DEVICE_ID, L9963E_VBATT_SUM_TH_ADDR, &vbat_sum_th_reg, 10U);
  if (st != L9963E_OK)
  {
    BMS_UartPrintf("[INIT][5] VBATT_SUM_TH fail st=%u\r\n", (unsigned)st);
    return HAL_ERROR;
  }
  BMS_UartPrintf("[INIT][5] ok\r\n");

  st = L9963E_enable_vref(&g_l9963, L9963_DEVICE_ID, 0U);
  if (st != L9963E_OK)
  {
    BMS_UartPrintf("[INIT][6] enable_vref fail st=%u\r\n", (unsigned)st);
    return HAL_ERROR;
  }
  BMS_UartPrintf("[INIT][6] ok\r\n");

  st = L9963E_setCommTimeout(&g_l9963, _2048MS, L9963_DEVICE_ID, 0U);
  if (st != L9963E_OK)
  {
    BMS_UartPrintf("[INIT][7] setCommTimeout fail st=%u\r\n", (unsigned)st);
    return HAL_ERROR;
  }
  BMS_UartPrintf("[INIT][7] ok\r\n");

  st = L9963E_set_enabled_cells(&g_l9963, L9963_DEVICE_ID, ENABLED_CELLS_MASK);
  if (st != L9963E_OK)
  {
    BMS_UartPrintf("[INIT][8] set_enabled_cells fail st=%u\r\n", (unsigned)st);
    return HAL_ERROR;
  }
  BMS_UartPrintf("[INIT][8] ok\r\n");

  g_l9963_ready = 1U;
  BMS_UartPrintf("[INIT] ready\r\n");
  return HAL_OK;
}

static HAL_StatusTypeDef BMS_ReadAll(void)
{
  const uint16_t cell_order[CELLS_N] = {
      L9963E_CELL1, L9963E_CELL2, L9963E_CELL3, L9963E_CELL4};
  L9963E_StatusTypeDef st;
  uint8_t data_ready = 0U;
  uint16_t value = 0U;
  uint32_t i;
  uint32_t wait_t0;

  for (i = 0U; i < 3U; i++)
  {
    st = L9963E_start_conversion(&g_l9963, L9963_DEVICE_ID, 0b000U, 0U);
    if (st == L9963E_OK)
    {
      break;
    }
    if (st == L9963E_READBACK_ERROR)
    {
      BMS_UartPrintf("[READ][1] start_conversion readback mismatch, continue\r\n");
      st = L9963E_OK;
      break;
    }
    BMS_UartPrintf("[READ][1] start_conversion fail st=%u(%s) retry=%lu\r\n",
                   (unsigned)st, BMS_StatusName(st), (unsigned long)(i + 1U));
    BMS_WakeupBurst(1U, 2U);
    HAL_Delay(3);
  }
  if (st != L9963E_OK)
  {
    return HAL_ERROR;
  }

  /* Bring-up mode: allow conversion to settle, do not gate on d_rdy bit. */
  HAL_Delay(25);
#if BMS_DIAG_DUMP_CELLS14
  BMS_DumpAllCellsRaw();
#endif

  for (i = 0U; i < CELLS_N; i++)
  {
    st = L9963E_TIMEOUT;
    for (wait_t0 = 0U; wait_t0 < 3U; wait_t0++)
    {
      st = L9963E_read_cell_voltage(&g_l9963, L9963_DEVICE_ID, cell_order[i], &value, &data_ready);
      if (st == L9963E_OK)
      {
        break;
      }
      HAL_Delay(2);
    }
    if (st != L9963E_OK)
    {
      BMS_UartPrintf("[READ][3] cell%lu read fail st=%u(%s)\r\n",
                     (unsigned long)(i + 1U), (unsigned)st, BMS_StatusName(st));
      return HAL_ERROR;
    }
    (void)data_ready;
    g_cells[i] = value;
  }

  st = L9963E_read_batt_voltage(&g_l9963, L9963_DEVICE_ID, &g_vtot, &g_vsumbatt);
  if (st != L9963E_OK)
  {
    BMS_UartPrintf("[READ][4] batt read fail st=%u(%s)\r\n", (unsigned)st, BMS_StatusName(st));
    g_vtot = 0U;
    g_vsumbatt = 0U;
  }

  return HAL_OK;
}

static void BMS_DumpAllCellsRaw(void)
{
  uint16_t raw = 0U;
  uint8_t d_rdy = 0U;
  L9963E_StatusTypeDef st;
  uint32_t i;
  char line[240];
  int len = 0;

  len += snprintf(&line[len], sizeof(line) - (size_t)len, "[CELLS14]");
  for (i = 0U; i < 14U; i++)
  {
    st = L9963E_read_cell_voltage(&g_l9963, L9963_DEVICE_ID, (L9963E_CellsTypeDef)(1U << i), &raw, &d_rdy);
    if (st == L9963E_OK)
    {
      len += snprintf(&line[len], sizeof(line) - (size_t)len, " %lu:%u/%u",
                      (unsigned long)(i + 1U), (unsigned)raw, (unsigned)d_rdy);
    }
    else
    {
      len += snprintf(&line[len], sizeof(line) - (size_t)len, " %lu:E%u",
                      (unsigned long)(i + 1U), (unsigned)st);
    }
    if (len >= (int)sizeof(line) - 20)
    {
      break;
    }
  }
  len += snprintf(&line[len], sizeof(line) - (size_t)len, "\r\n");
  BMS_UartPrintf("%s", line);
}

static void BMS_LogSnapshot(void)
{
  uint32_t cell_mv_0 = ((uint32_t)g_cells[0] * 89U) / 1000U;
  uint32_t cell_mv_1 = ((uint32_t)g_cells[1] * 89U) / 1000U;
  uint32_t cell_mv_2 = ((uint32_t)g_cells[2] * 89U) / 1000U;
  uint32_t cell_mv_3 = ((uint32_t)g_cells[3] * 89U) / 1000U;
  uint32_t vtot_mv = ((uint32_t)g_vtot * 133U) / 100U;
  uint32_t vsum_mv = ((uint32_t)g_vsumbatt * 89U) / 1000U;

  BMS_UartPrintf("C1=%lu C2=%lu C3=%lu C4=%lu mV | VTOT=%lu VSUM=%lu mV (raw %u %u %u %u, %u, %lu)\r\n",
                 (unsigned long)cell_mv_0,
                 (unsigned long)cell_mv_1,
                 (unsigned long)cell_mv_2,
                 (unsigned long)cell_mv_3,
                 (unsigned long)vtot_mv,
                 (unsigned long)vsum_mv,
                 (unsigned)g_cells[0],
                 (unsigned)g_cells[1],
                 (unsigned)g_cells[2],
                 (unsigned)g_cells[3],
                 (unsigned)g_vtot,
                 (unsigned long)g_vsumbatt);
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
  MX_USART2_UART_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  BMS_UartPrintf("\r\n[BMS] boot\r\n");
  HAL_Delay(500);

  if (BMS_L9963Init() == HAL_OK)
  {
    if (BMS_ReadAll() == HAL_OK)
    {
      BMS_LogSnapshot();
    }
    else
    {
      BMS_UartPrintf("[READ] first read fail\r\n");
    }
  }
  else
  {
    BMS_UartPrintf("[INIT] first init fail\r\n");
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (g_l9963_ready == 0U)
    {
      if (BMS_L9963Init() != HAL_OK)
      {
        BMS_UartPrintf("[INIT] retry fail\r\n");
      }
    }
    else
    {
      if (BMS_ReadAll() == HAL_OK)
      {
        BMS_LogSnapshot();
      }
      else
      {
        BMS_UartPrintf("[READ] fail, reinit\r\n");
        g_l9963_ready = 0U;
      }
    }
    HAL_Delay(L9963_READ_PERIOD_MS);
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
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
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, L9963T_NCS_GPIO_OUT_Pin|L9963T_DIS_GPIO_INOUT_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, L9963T_ISOFREQ_GPIO_OUT_Pin|L9963T_TXEN_GPIO_OUT_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : L9963T_NCS_GPIO_OUT_Pin L9963T_DIS_GPIO_INOUT_Pin */
  GPIO_InitStruct.Pin = L9963T_NCS_GPIO_OUT_Pin|L9963T_DIS_GPIO_INOUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : L9963T_ISOFREQ_GPIO_OUT_Pin L9963T_TXEN_GPIO_OUT_Pin */
  GPIO_InitStruct.Pin = L9963T_ISOFREQ_GPIO_OUT_Pin|L9963T_TXEN_GPIO_OUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : L9963T_BNE_GPIO_IN_Pin */
  GPIO_InitStruct.Pin = L9963T_BNE_GPIO_IN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(L9963T_BNE_GPIO_IN_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
