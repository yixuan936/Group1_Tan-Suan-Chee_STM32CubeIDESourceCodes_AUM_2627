/* USER CODE BEGIN Header */

/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "adc.h"          /* Task 3: sampling (ADC1, PA1)        */
#include "processing.h"   /* Task 6: FFT -> speed                 */
#include "comparator.h"   /* Task 4: comparator edge counting     */
#include "display.h"      /* Task 5: LCD driver + menu (method, unit) */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* Latest result of one measuring pipeline (ADC/FFT or comparator) */
typedef struct
{
    float   freq_hz;     /* measured Doppler frequency            */
    float   speed_ms;    /* speed in m/s (base unit)               */
    uint8_t valid;       /* 1 = real signal, 0 = no signal         */
    uint8_t updated;     /* 1 = new result not yet shown           */
} PipelineResult;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SIGNAL_SOURCE   0        /* 0 = real samples from the ADC on A1 (PA1)
                                    1 = test sine inside the chip (no generator) */
#define TEST_FREQ_HZ    512.0f   /* test sine: 512 Hz = 7.30 m/s (fixed speed)   */
#define TEST_AMPL       600.0f   /* test sine amplitude in ADC codes             */
#define USE_WINDOW      1        /* Hann window for the FFT                      */
#define COMP_F_MIN_HZ   185U     /* comparator result outside this band          */
#define COMP_F_MAX_HZ   600U     /*   = "no signal" (same band as the FFT search) */
#define UART_PRINT_BOTH 0        /* 1 = print BOTH pipelines to PuTTY (to compare
                                    ADC vs comparator side by side), 0 = only the
                                    selected one                                  */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
DMA_HandleTypeDef hdma_adc1;

COMP_HandleTypeDef hcomp1;

TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim7;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static char     uart_buf[200];          /* text for PuTTY                       */
#if SIGNAL_SOURCE == 1
static uint16_t test_buf[PROC_N];       /* made-up samples (look like ADC data) */
#endif
static PipelineResult g_adc = {0};       /* Pipeline A: ADC -> FFT      */
static PipelineResult g_cmp = {0};       /* Pipeline B: comparator      */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM6_Init(void);
static void MX_ADC2_Init(void);
static void MX_COMP1_Init(void);
static void MX_TIM7_Init(void);
/* USER CODE BEGIN PFP */
static void UART_Print(const char *text);
static void UART_PrintResult(const char *tag, float freq_hz, float speed_ms, uint8_t valid);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_TIM6_Init();
  MX_ADC2_Init();
  MX_COMP1_Init();
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */
  /* Interrupt priorities (0 = most important). The comparator must never miss
     an edge, even while a DMA/FFT batch is being handled.                      */
  HAL_NVIC_SetPriority(COMP_IRQn,          0, 0);   /* comparator edges        */
  HAL_NVIC_SetPriority(TIM7_IRQn,          1, 0);   /* 1 s counting window     */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 2, 0);   /* ADC batch finished      */

  LCD_Init();                            /* LCD driver                      */
  LCD_PrintLine(0, "EEEE2072 Radar");
  LCD_PrintLine(1, "Speed detector");

  Processing_Init();                     /* FFT tables + Hann window        */
  Processing_SetWindow(USE_WINDOW);

  UART_Print("\r\n=== EEEE2072 Doppler radar speed detector ===\r\n");
  UART_Print("UP = Comparator <-> ADC (FFT),  DOWN = m/s -> mph -> km/h\r\n");

#if SIGNAL_SOURCE == 1
  /* fake batch like the ADC would give: 2048 offset + sine + small noise */
  {
      uint32_t seed = 12345;
      for (uint32_t i = 0; i < PROC_N; i++)
      {
          seed = seed * 1103515245UL + 12345UL;
          float noise = (float)((seed >> 16) % 21U) - 10.0f;
          float x = 2048.0f + TEST_AMPL *
                    sinf(2.0f * 3.14159265f * TEST_FREQ_HZ * (float)i / (float)PROC_FS_HZ)
                    + noise;
          test_buf[i] = (uint16_t)(x + 0.5f);
      }
  }
#else
  if (ADC_Init() != HAL_OK)              /* ADC path: 4 kHz sampling on PA1 */
  {
      LCD_PrintLine(0, "ADC INIT ERROR");
      Error_Handler();
  }
#endif
  /* Comparator path: PC5 (signal) vs 1/2 VrefInt (~0.61 V) -> TIM7 1 s window */
  Comparator_Init(&hcomp1, &htim7);
  if (Comparator_Start() != HAL_OK)
  {
      LCD_PrintLine(0, "COMP INIT ERROR");
      Error_Handler();
  }

  HAL_Delay(1500);                       /* show the splash screen          */

  Display_Init();                        /* START screen: method + unit     */
  UART_Print("Start: method = Comparator, unit = m/s\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* ================= 1. User interface (buttons + LCD) ================= */
    Display_Task();                         /* every loop: never miss a press */

    MeasureMode mode = Display_GetMode();   /* UP   : Comparator <-> ADC      */
    SpeedUnit   unit = Display_GetUnit();   /* DOWN : m/s -> mph -> km/h      */

    static MeasureMode last_mode = MODE_COMPARATOR;
    static SpeedUnit   last_unit = UNIT_MS;
    if (mode != last_mode || unit != last_unit)
    {
        int len = snprintf(uart_buf, sizeof(uart_buf),
                           ">> method = %s, unit = %s\r\n",
                           Display_ModeText(mode), Display_UnitText(unit));
        HAL_UART_Transmit(&huart2, (uint8_t *)uart_buf, (uint16_t)len, HAL_MAX_DELAY);
        last_mode = mode;
        last_unit = unit;
    }

    /* ============ 2. Pipeline A: ADC -> FFT (always running) ============= */
    const uint16_t *s = NULL;
#if SIGNAL_SOURCE == 1
    static uint32_t t_batch = 0;               /* pretend a batch every 256 ms */
    if (HAL_GetTick() - t_batch >= 256U) { t_batch = HAL_GetTick(); s = test_buf; }
#else
    if (ADC_IsReady()) { s = ADC_GetBuffer(); }
#endif
    if (s != NULL)
    {
        ProcResult r;
        Processing_Run(s, &r);                 /* Hann window + FFT + peak     */
#if SIGNAL_SOURCE == 0
        ADC_Restart();                         /* next 1024 samples            */
#endif
        g_adc.freq_hz  = r.freq_hz;
        g_adc.speed_ms = r.speed_ms;
        g_adc.valid    = r.valid;
        g_adc.updated  = 1;
#if UART_PRINT_BOTH
        UART_PrintResult("ADC", r.freq_hz, r.speed_ms, r.valid);
#endif
    }

    /* ======== 3. Pipeline B: comparator edge count (always running) ======= */
    if (Comparator_NewDataReady())             /* TIM7: every 1 s              */
    {
        uint32_t count = Comparator_GetCount();
        g_cmp.freq_hz  = Comparator_GetFrequencyHz();
        g_cmp.speed_ms = Comparator_GetSpeedMS();
        g_cmp.valid    = (count >= COMP_F_MIN_HZ && count <= COMP_F_MAX_HZ) ? 1U : 0U;
        g_cmp.updated  = 1;
#if UART_PRINT_BOTH
        UART_PrintResult("CMP", g_cmp.freq_hz, g_cmp.speed_ms, g_cmp.valid);
#endif
    }

    /* ===== 4. Data binding: show ONLY the method the user selected ======= */
    PipelineResult *sel = (mode == MODE_ADC) ? &g_adc : &g_cmp;
    if (sel->updated)
    {
        sel->updated = 0;
        Display_SetMeasurement(mode, sel->speed_ms, sel->freq_hz, sel->valid);
#if !UART_PRINT_BOTH
        UART_PrintResult((mode == MODE_ADC) ? "ADC" : "CMP",
                         sel->freq_hz, sel->speed_ms, sel->valid);
#endif
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);   /* blinks = new result   */
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration (HSI 16 MHz -> PLL -> 80 MHz)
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration (ADC clock from PLLSAI1)
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCCLKSOURCE_PLLSAI1;
  PeriphClkInit.PLLSAI1.PLLSAI1Source = RCC_PLLSOURCE_HSI;
  PeriphClkInit.PLLSAI1.PLLSAI1M = 1;
  PeriphClkInit.PLLSAI1.PLLSAI1N = 8;
  PeriphClkInit.PLLSAI1.PLLSAI1P = RCC_PLLP_DIV7;
  PeriphClkInit.PLLSAI1.PLLSAI1Q = RCC_PLLQ_DIV2;
  PeriphClkInit.PLLSAI1.PLLSAI1R = RCC_PLLR_DIV2;
  PeriphClkInit.PLLSAI1.PLLSAI1ClockOut = RCC_PLLSAI1_ADC1CLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function (Doppler signal on PA1, TIM6 trigger)
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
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
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T6_TRGO;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief COMP1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_COMP1_Init(void)
{

  /* USER CODE BEGIN COMP1_Init 0 */

  /* USER CODE END COMP1_Init 0 */

  /* USER CODE BEGIN COMP1_Init 1 */

  /* USER CODE END COMP1_Init 1 */
  hcomp1.Instance = COMP1;
  hcomp1.Init.InvertingInput = COMP_INPUT_MINUS_1_2VREFINT;   /* ~0.61 V */
  hcomp1.Init.NonInvertingInput = COMP_INPUT_PLUS_IO1;
  hcomp1.Init.OutputPol = COMP_OUTPUTPOL_NONINVERTED;
  hcomp1.Init.Hysteresis = COMP_HYSTERESIS_MEDIUM;
  hcomp1.Init.BlankingSrce = COMP_BLANKINGSRC_NONE;
  hcomp1.Init.Mode = COMP_POWERMODE_HIGHSPEED;
  hcomp1.Init.WindowMode = COMP_WINDOWMODE_DISABLE;
  hcomp1.Init.TriggerMode = COMP_TRIGGERMODE_IT_RISING;
  if (HAL_COMP_Init(&hcomp1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN COMP1_Init 2 */

  /* USER CODE END COMP1_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 79;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 249;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief TIM7 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM7_Init(void)
{

  /* USER CODE BEGIN TIM7_Init 0 */

  /* USER CODE END TIM7_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM7_Init 1 */

  /* USER CODE END TIM7_Init 1 */
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 7999;
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 9999;
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM7_Init 2 */

  /* USER CODE END TIM7_Init 2 */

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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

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
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* LCD pins: RS=PA9, D7=PA8, E=PC7, D4=PB5, D5=PB4, D6=PB10 */
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

  GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_8;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_7;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_4 | GPIO_PIN_10;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* Send a text string to the PC (PuTTY) through USART2. */
static void UART_Print(const char *text)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)text, (uint16_t)strlen(text), HAL_MAX_DELAY);
}

/* One result line for PuTTY, e.g.
   [CMP] f=441.0 Hz  v=6.29 m/s = 22.63 km/h = 14.07 mph  valid=1  | LCD unit=km/h */
static void UART_PrintResult(const char *tag, float freq_hz, float speed_ms, uint8_t valid)
{
    uint32_t f10    = (uint32_t)(freq_hz  * 10.0f    + 0.5f);
    uint32_t ms100  = (uint32_t)(speed_ms * 100.0f   + 0.5f);
    uint32_t kmh100 = (uint32_t)(speed_ms * 360.0f   + 0.5f);
    uint32_t mph100 = (uint32_t)(speed_ms * 223.694f + 0.5f);
    int len = snprintf(uart_buf, sizeof(uart_buf),
        "[%s] f=%lu.%lu Hz  v=%lu.%02lu m/s = %lu.%02lu km/h = %lu.%02lu mph  valid=%u  | LCD unit=%s\r\n",
        tag,
        (unsigned long)(f10 / 10), (unsigned long)(f10 % 10),
        (unsigned long)(ms100 / 100), (unsigned long)(ms100 % 100),
        (unsigned long)(kmh100 / 100), (unsigned long)(kmh100 % 100),
        (unsigned long)(mph100 / 100), (unsigned long)(mph100 % 100),
        (unsigned)valid, Display_UnitText(Display_GetUnit()));
    HAL_UART_Transmit(&huart2, (uint8_t *)uart_buf, (uint16_t)len, HAL_MAX_DELAY);
}

/* COMP1 rising edge (signal went above the threshold) -> count it */
void HAL_COMP_TriggerCallback(COMP_HandleTypeDef *hcomp)
{
    Comparator_OnEdge(hcomp);
}

/* Timer update interrupt. Only TIM7 (1 s window) uses it.
   TIM6 only triggers the ADC, it has no interrupt. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    Comparator_OnTimerTick(htim);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */

  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */

     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
