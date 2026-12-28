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
#include "cc_state.h"
#include "cc_inputs.h"
#include "cc_control.h"
#include "sys_uart.h"
#include "sys_can.h"
#include "can_dispatch.h"
#include "motor_can.h"
#include "bms_can.h"
#include "mppt_can.h"
#include "piboard_can.h"
#include "dcdc_can.h"
#include "sys_flash.h"
#include "sys_cc_dac.h"
#include "sys_info_dac.h"
#include "sys_imu.h"
#include "sys_time.h"
#include "sys_wdg.h"
#include "cli.h"
#include "vehicle_data.h"
#include "cc_gradient.h"
#include "po_optimizer.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* Init progress, readable in the debugger. A halt leaves the failing stage in initStage. */
typedef enum {
  STAGE_PERIPHERALS = 0,   /* Also the value if a CubeMX peripheral init failed. */
  STAGE_UART,
  STAGE_CAN,
  STAGE_FLASH,
  STAGE_CC_DAC,
  STAGE_INFO_DAC,
  STAGE_IMU,
  STAGE_CLI,
  STAGE_CC_INPUTS,
  STAGE_RUNNING            /* All inits passed; the main loop stays on this value. */
} initStage_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define INIT_STEP(stage, call) \
  do { initStage = (stage); sys_feedWdg(); if (!(call)) { Error_Handler(); } } while (0)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;

IWDG_HandleTypeDef hiwdg;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_rx;

/* USER CODE BEGIN PV */

volatile initStage_t initStage = STAGE_PERIPHERALS;

/* TRUE if the last reset was the watchdog. */
volatile uint8_t resetByWatchdog = FALSE;

/* Confirmed project bus: SYS_CAN_LV (CAN1).
 * Confirmed datasheet default: 125 kbit/s. The firmware's CAN1 is 500 kbit/s.
 * TODO: Verify the ordered MPPT bitrate and the vehicle LV bitrate before
 * enabling routes. Both must match.
 * TODO: Verify each unit's rotary position and actual base CAN ID. Use
 * MPPT_CAN_DEFAULT_BASE(position) only if the default general ID is confirmed.
 * TODO: Measure input, output and status broadcast periods on the installed units.
 */
#define MPPT_BASE_UNCONFIGURED 0x800U
static const uint16_t mppt_base_ids[VEHICLE_DATA_MPPT_COUNT] = {
    MPPT_BASE_UNCONFIGURED, /* MPPT 1 */
    MPPT_BASE_UNCONFIGURED, /* MPPT 2 */
    MPPT_BASE_UNCONFIGURED  /* MPPT 3 */
};

/* TODO: Verify that the installed motor controller supports the Kelly KLS
 * Broadcast CAN 1.1 protocol. Measure the tire's rolling circumference and
 * confirm the motor-to-wheel ratio (motor revolutions per wheel revolution).
 * Zero leaves RPM telemetry usable and vehicle speed invalid.
 */
static const float motor_wheel_circumference_m = 0.0f;
static const float motor_to_wheel_ratio = 0.0f;

/* Written only from the main loop. */
static vehicle_data_t vehicle_data;

/* Starting times for each task update, to be modified*/
static sys_timer_t speedDataTimer = { .timerLengthMs = 20U };
static sys_timer_t cruiseTimer = { .timerLengthMs = 50U };
static sys_timer_t optimizerTimer = { .timerLengthMs = PO_PERIOD_MS };

/* UTC clock, anchored by GPS time. Declared extern in sys_time.h. */
wall_clock_t wall_clock;

/* TODO: Fill in the PiBoard protocol settings from a verified capture or
 * sender specification. Zeroed orders, sizes, timeouts and scaling are
 * unconfigured. Keep each stream disabled until its settings are confirmed.
 */
static const piboard_can_config_t piboard_config = {
    .gps = {.verified = FALSE, .valid_fix_code = -1},
    .wind = {.verified = FALSE, .healthy_code = -1}
};

/* TODO: Verify the Frame 1 layout separately. Enable battery-side power
 * only after confirming that BMS voltage and DCDC input current describe
 * the converter's total input draw, and set the verified current sign.
 */
static const dcdc_can_config_t dcdc_config = {0};

/* Active-high: BRAKE, FORWARD, REVERSE and MODE_SWITCH (HI = pressed). */
static const cc_inputs_config_t cc_input_config = {
    .mode_active_level = CC_INPUT_ACTIVE_HIGH,
    .brake_active_level = CC_INPUT_ACTIVE_HIGH,
    .forward_active_level = CC_INPUT_ACTIVE_HIGH,
    .reverse_active_level = CC_INPUT_ACTIVE_HIGH,
    .forward_rule = CC_FORWARD_REQUIRED,
    .mode_button_enabled = TRUE,
    .mode_debounce_ms = 20U
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_CAN1_Init(void);
static void MX_CAN2_Init(void);
static void MX_SPI1_Init(void);
static void MX_SPI2_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_IWDG_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static uint8_t init_can_routes(void)
{
  static const uint8_t mppt_offsets[] = {MPPT_CAN_INPUT, MPPT_CAN_OUTPUT, MPPT_CAN_STATUS};
  static canRoute_t routes[8U + VEHICLE_DATA_MPPT_COUNT * sizeof(mppt_offsets)] = {
      {SYS_CAN_HV, MOTOR_CAN_MEASUREMENTS_ID, TRUE, motor_can_handle, 0U},
      {SYS_CAN_HV, MOTOR_CAN_STATUS_ID, TRUE, motor_can_handle, 0U},
      {SYS_CAN_LV, BMS_CAN_PACK_ID, FALSE, bms_can_handle, 0U},
      {SYS_CAN_LV, BMS_CAN_CURRENT_ID, FALSE, bms_can_handle, 0U},
      {SYS_CAN_LV, BMS_CAN_STATUS_ID, FALSE, bms_can_handle, 0U},
      {PIBOARD_CAN_BUS, PIBOARD_CAN_GPS_ID, PIBOARD_CAN_EXT, piboard_can_handle_gps, 0U},
      {PIBOARD_CAN_BUS, PIBOARD_CAN_WIND_ID, PIBOARD_CAN_EXT, piboard_can_handle_wind, 0U},
      {DCDC_CAN_BUS, DCDC_CAN_ID, DCDC_CAN_EXT, dcdc_can_handle, 0U}
  };
  size_t count = 8U;

  for (uint8_t i = 0U; i < VEHICLE_DATA_MPPT_COUNT; i++) {
    const uint16_t base = mppt_base_ids[i];
    if (base == MPPT_BASE_UNCONFIGURED) {
      continue;
    }
    if (base > 0x7F0U || (base & 0xFU) != 0U) {
      Error_Handler();
    }
    for (size_t j = 0U; j < sizeof(mppt_offsets) / sizeof(mppt_offsets[0]); j++) {
      routes[count++] = (canRoute_t){SYS_CAN_LV, base + mppt_offsets[j],
                                      MPPT_CAN_EXT, mppt_can_handle, i};
    }
  }
  /* Filter by the same bus, ID and frame format that the dispatcher uses.
   * Unconsumed traffic such as BMS cell broadcasts never enters the FIFO.
   */
  sys_canFilter_t filters[sizeof(routes) / sizeof(routes[0])];
  for (size_t i = 0U; i < count; i++) {
    for (size_t previous = 0U; previous < i; previous++) {
      if (routes[i].bus == routes[previous].bus && routes[i].id == routes[previous].id &&
          routes[i].ext == routes[previous].ext) {
        return FALSE; /* A frame must map to exactly one device. */
      }
    }
    filters[i] = (sys_canFilter_t){routes[i].bus, routes[i].id, routes[i].ext};
  }
  can_dispatch_init(routes, count);
  return sys_canInit(filters, count);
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
  resetByWatchdog = __HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) ? TRUE : FALSE;
  __HAL_RCC_CLEAR_RESET_FLAGS();
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* Stop the watchdog counting while halted in the debugger. */
  __HAL_DBGMCU_FREEZE_IWDG();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_CAN2_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  MX_IWDG_Init();
  /* USER CODE BEGIN 2 */
  INIT_STEP(STAGE_UART, sys_uartInit());
  INIT_STEP(STAGE_CAN, init_can_routes());
  INIT_STEP(STAGE_FLASH, sys_flashInit());
  INIT_STEP(STAGE_CC_DAC, sys_ccDacInit());
  INIT_STEP(STAGE_INFO_DAC, sys_infoDacInit());
  INIT_STEP(STAGE_IMU, sys_imuInit());
  if (resetByWatchdog) {
    CLI_Print("Reset: watchdog\r\n");
  }
  INIT_STEP(STAGE_CLI, CLI_Init());
  vehicle_data_init(&vehicle_data);
  motor_can_init(motor_wheel_circumference_m, motor_to_wheel_ratio);
  sys_wallClockInit(&wall_clock);
  piboard_can_init(&piboard_config);
  dcdc_can_init(&dcdc_config);
  cc_gradient_init();
  cc_state_init();            // Initialize cc state
  cc_control_init();
  po_optimizer_init();
  INIT_STEP(STAGE_CC_INPUTS, cc_inputs_init(&cc_input_config));

  /* Initialize individual timers */
  sys_timerInit(&speedDataTimer);
  sys_timerInit(&cruiseTimer);
  sys_timerInit(&optimizerTimer);

  initStage = STAGE_RUNNING;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* Time triggered superloop*/
    cc_control_service();

    (void)can_dispatch_process(&vehicle_data);
    motor_can_apply_speed_fault(&vehicle_data);

    /* Restart due timers to skip missed periods after a long loop pass. */
    if (sys_checkOutTimerMs(&speedDataTimer)) {
        sys_timerInit(&speedDataTimer);
        cc_gradient_update(&vehicle_data);
    }

    /* Read after the CAN dispatch: a frame stamped later than now_ms reads as stale. */
    const uint32_t now_ms = sys_getTimeMs();
    mppt_can_expire_status(&vehicle_data, now_ms);
    dcdc_can_update_aux_power(&vehicle_data, now_ms);
    po_optimizer_check_soc(&vehicle_data, now_ms);

    if (sys_checkOutTimerMs(&optimizerTimer)) {
        sys_timerInit(&optimizerTimer);
        po_optimizer_update(&vehicle_data, now_ms);
    }

    float measured_speed_mps = vehicle_data.current_speed.value;
    uint8_t speed_valid = validate_cc_data(&vehicle_data, now_ms);

    /* The CLI test stub, when on, replaces the real speed (dry run). */
    float test_speed_mps;
    if (cc_control_speed(&test_speed_mps)) {
        measured_speed_mps = test_speed_mps;
        speed_valid = TRUE;
    }

    /* Consume button events and check permission every pass. Mode changes and
     * loss of valid feedback must not wait for the normal 50 ms control period. */
    cc_inputs_t inputs = cc_inputs_update();
    const cc_state_t previous_state = cc_state_get();
    cc_state_update(inputs.mode_pressed, inputs.cruise_allowed && speed_valid,
                    vehicle_data_soc_allows_power_opt(&vehicle_data, now_ms));
    const cc_state_t state = cc_state_get();
    const uint8_t cruise_due = sys_checkOutTimerMs(&cruiseTimer);
    if (cruise_due || state != previous_state) {
        sys_timerInit(&cruiseTimer);
        cc_control_update(state, measured_speed_mps, speed_valid);
    }

    CLI_Process();

    /* Once per pass, only after everything above has run. */
    sys_feedWdg();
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 128;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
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

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_144CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_11;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 4;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief CAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN2_Init(void)
{

  /* USER CODE BEGIN CAN2_Init 0 */

  /* USER CODE END CAN2_Init 0 */

  /* USER CODE BEGIN CAN2_Init 1 */

  /* USER CODE END CAN2_Init 1 */
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 8;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = DISABLE;
  hcan2.Init.AutoWakeUp = DISABLE;
  hcan2.Init.AutoRetransmission = DISABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  hcan2.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN2_Init 2 */

  /* USER CODE END CAN2_Init 2 */

}

/**
  * @brief IWDG Initialization Function
  * @param None
  * @retval None
  */
static void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_4;
  hiwdg.Init.Reload = 1999;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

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
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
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
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 63;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */
  HAL_TIM_Base_Start(&htim2);
  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(MUX_SEL_GPIO_Port, MUX_SEL_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPI2_SCSN_GPIO_Port, SPI2_SCSN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, BLUE_Pin|GREEN_Pin|RED_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RESET_INFO_DAC_GPIO_Port, RESET_INFO_DAC_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, SPI1_SCSN_FLASH_Pin|SPI1_SCSN_DAC_Pin|SPI1_SCSN_IMU_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : BRAKE_Pin REVERSE_Pin MODE_SWITCH_Pin */
  GPIO_InitStruct.Pin = BRAKE_Pin|REVERSE_Pin|MODE_SWITCH_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : FORWARD_Pin */
  GPIO_InitStruct.Pin = FORWARD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(FORWARD_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : MUX_SEL_Pin RESET_INFO_DAC_Pin */
  GPIO_InitStruct.Pin = MUX_SEL_Pin|RESET_INFO_DAC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : SPI2_SCSN_Pin SPI1_SCSN_FLASH_Pin SPI1_SCSN_DAC_Pin SPI1_SCSN_IMU_Pin */
  GPIO_InitStruct.Pin = SPI2_SCSN_Pin|SPI1_SCSN_FLASH_Pin|SPI1_SCSN_DAC_Pin|SPI1_SCSN_IMU_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : BLUE_Pin GREEN_Pin RED_Pin */
  GPIO_InitStruct.Pin = BLUE_Pin|GREEN_Pin|RED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_NVIC_SetPriority(EXTI1_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI2_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);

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
