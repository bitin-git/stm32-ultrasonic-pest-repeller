/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
TIM_HandleTypeDef htim1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* USER CODE BEGIN 0 */
#include <stdlib.h>
#include <stdint.h>

/* Pin mapping — matches your MX_GPIO_Init() */
#define T1_PORT GPIOA
#define T1_PIN  GPIO_PIN_11  // transducer 1 control
#define T2_PORT GPIOA
#define T2_PIN  GPIO_PIN_12   // transducer 2
#define T3_PORT GPIOA
#define T3_PIN  GPIO_PIN_13  // transducer 3

#define DRIVER_EN_PORT GPIOB
#define DRIVER_EN_PIN  GPIO_PIN_7

#define LED_PORT GPIOA
#define LED_PIN  GPIO_PIN_10

/* Timing / sweep configuration */
#define MODE_DURATION_MS      30000U  // 30s per mode
#define PER_TX_ACTIVE_MS      5000U   // 5s active sweep per transducer in Mode1
#define PER_TX_GAP_MS         2500U   // 2.5s silence gap between tx in Mode1

/* Sweep step selection (recommended) */
#define STEP_HZ               200U    // 200 Hz step
#define DIRECTIONS            2       // up + down
/* For Mode2 */
#define MODE2_ON_MS           2500U   // 2.5s ON per tx
#define MODE2_OFF_MS          2500U   // 2.5s OFF per tx

/* Transducer bands (Hz) */
typedef struct { uint32_t min; uint32_t max; } band_t;
static const band_t bands[3] = {
  {25000U, 35000U},  // T1 ~30k
  {35000U, 45000U},  // T2 ~40k
  {45000U, 55000U}   // T3 ~50k
};

/* External TIM handle from CubeMX */
extern TIM_HandleTypeDef htim1;

/* DWT microsecond delay init */
static inline void dwt_init(void) {
  /* enable trace and DWT */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}
static inline void delay_us(uint32_t us) {
  uint32_t start = DWT->CYCCNT;
  uint32_t ticks = (SystemCoreClock / 1000000U) * us;
  while ((DWT->CYCCNT - start) < ticks) { __NOP(); }
}

/* MOE control (TIM1 BDTR) */
static inline void moe_disable(void) { htim1.Instance->BDTR &= ~TIM_BDTR_MOE; }
static inline void moe_enable(void)  { htim1.Instance->BDTR |= TIM_BDTR_MOE; }

/* Safe switch helpers */
static void switches_all_off(void) {
  HAL_GPIO_WritePin(T1_PORT, T1_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(T2_PORT, T2_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(T3_PORT, T3_PIN, GPIO_PIN_RESET);
}
static void set_switch_single(uint8_t idx) {
  switches_all_off();
  if (idx == 0) HAL_GPIO_WritePin(T1_PORT, T1_PIN, GPIO_PIN_SET);
  else if (idx == 1) HAL_GPIO_WritePin(T2_PORT, T2_PIN, GPIO_PIN_SET);
  else if (idx == 2) HAL_GPIO_WritePin(T3_PORT, T3_PIN, GPIO_PIN_SET);
}

/* Safe switching sequence:
   - disable MOE, short settle, change switch, short settle, enable MOE */
static void safe_switch_to(uint8_t idx) {
  const uint32_t DISABLE_US = 500;  // conservative
  const uint32_t POST_US = 200;
  moe_disable();
  delay_us(DISABLE_US);
  set_switch_single(idx);
  delay_us(POST_US);
  moe_enable();
}

/* Set PWM frequency (50% duty for CH1 & CH2) */
static void set_pwm_frequency(TIM_HandleTypeDef *htim, uint32_t freq_hz) {
  if (freq_hz == 0) {
    __HAL_TIM_SET_AUTORELOAD(htim, 1);
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_2, 0);
    htim->Instance->EGR = TIM_EGR_UG;
    return;
  }
  uint32_t timclk = SystemCoreClock; // usually 72 MHz
  uint32_t arr = (timclk / freq_hz) - 1;
  if (arr > 0xFFFFU) arr = 0xFFFFU;
  __HAL_TIM_SET_AUTORELOAD(htim, (uint16_t)arr);
  __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, (uint16_t)(arr/2));
  __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_2, (uint16_t)(arr/2));
  htim->Instance->EGR = TIM_EGR_UG;
}

/* Smooth up-down sweep that fills 'duration_ms' for given band */
static void smooth_sweep_fill(uint8_t tx_idx, uint32_t duration_ms) {
  band_t b = bands[tx_idx];
  uint32_t span = b.max - b.min;
  uint32_t steps_one_dir = span / STEP_HZ;
  if (steps_one_dir == 0) steps_one_dir = 1;
  /* total steps (up+down) */
  uint32_t total_steps = steps_one_dir * DIRECTIONS;
  uint32_t step_ms = duration_ms / total_steps;
  if (step_ms == 0) step_ms = 1;

  uint32_t freq = b.min;
  int dir = 1; // 1 = up, -1 = down
  for (uint32_t step = 0; step < total_steps; ++step) {
    set_pwm_frequency(&htim1, freq);
    HAL_Delay(step_ms);
    /* step frequency */
    if (dir > 0) {
      if (freq + STEP_HZ >= b.max) { freq = b.max; dir = -1; }
      else freq += STEP_HZ;
    } else {
      if (freq <= b.min + STEP_HZ) { freq = b.min; dir = 1; }
      else freq -= STEP_HZ;
    }
  }
  set_pwm_frequency(&htim1, 0); // silence after block
}

/* Mode2 single-block: pick random freq in band's range and run for on_ms */
static void random_block(uint8_t tx_idx, uint32_t on_ms) {
  band_t b = bands[tx_idx];
  uint32_t span = b.max - b.min + 1;
  uint32_t r = (uint32_t)rand();
  uint32_t f = b.min + (r % span);
  set_pwm_frequency(&htim1, f);
  HAL_Delay(on_ms);
  set_pwm_frequency(&htim1, 0);
}

/* USER CODE END 0 */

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
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  /* USER CODE BEGIN 2 */

  /* Initialize DWT for microsecond delays */
  dwt_init();

  /* Ensure switches off and driver disabled on boot */
  switches_all_off();
  HAL_GPIO_WritePin(DRIVER_EN_PORT, DRIVER_EN_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);

  /* Start TIM1 PWM channels (complementary outputs) */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);

  /* Keep MOE disabled until first safe switch */
  moe_disable();

  /* small stabilization delay */
  HAL_Delay(200);

  /* enable gate drivers globally (SD line) */
  HAL_GPIO_WritePin(DRIVER_EN_PORT, DRIVER_EN_PIN, GPIO_PIN_SET);

  /* seed RNG */
  srand((uint32_t)(HAL_GetTick() ^ (uint32_t)(DBGMCU->IDCODE)));

  /* Indicate ready */
  HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);

  /* Main auto-cycle state */
  uint32_t mode_switch_ts = HAL_GetTick();
  uint8_t current_mode = 1; // 1 = Mode1, 2 = Mode2

  while (1)
  {
    uint32_t now = HAL_GetTick();

    /* Auto toggle mode every MODE_DURATION_MS */
    if ((now - mode_switch_ts) >= MODE_DURATION_MS) {
      mode_switch_ts = now;
      current_mode = (current_mode == 1) ? 2 : 1;
      HAL_GPIO_TogglePin(LED_PORT, LED_PIN); // visual toggle on mode change
    }

    if (current_mode == 1) {
      /* Mode1: for each transducer: sweep PER_TX_ACTIVE_MS then silence PER_TX_GAP_MS.
         After 3 blocks do remaining silence so full mode lasts MODE_DURATION_MS. */
      uint32_t block_start = HAL_GetTick();
      for (uint8_t tx = 0; tx < 3; ++tx) {
        /* safe switch */
        safe_switch_to(tx);
        /* smooth sweep for PER_TX_ACTIVE_MS */
        smooth_sweep_fill(tx, PER_TX_ACTIVE_MS);
        /* silence gap */
        set_pwm_frequency(&htim1, 0);
        HAL_Delay(PER_TX_GAP_MS);
      }
      /* compute elapsed in this mode's sequence and sleep remaining to fill MODE_DURATION_MS */
      uint32_t elapsed = HAL_GetTick() - block_start;
      if (elapsed < MODE_DURATION_MS) {
        uint32_t rem = MODE_DURATION_MS - elapsed;
        /* ensure outputs off during remainder */
        moe_disable();
        switches_all_off();
        set_pwm_frequency(&htim1, 0);
        HAL_Delay(rem);
        /* re-enable MOE will occur at next safe_switch_to when needed */
      }
    } else {
      /* Mode2: For each transducer: ON for MODE2_ON_MS (random freq), OFF for MODE2_OFF_MS.
         Repeat twice to fill 30s (3*(2.5+2.5)=15s) => do two full passes */
      for (int pass = 0; pass < 2; ++pass) {
        for (uint8_t tx = 0; tx < 3; ++tx) {
          safe_switch_to(tx);
          random_block(tx, MODE2_ON_MS);
          /* force silence */
          set_pwm_frequency(&htim1, 0);
          HAL_Delay(MODE2_OFF_MS);
        }
      }
      /* after Mode2 pass, loop will check mode timer and possibly switch */
    }
  } // end while

  /* USER CODE END 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 2399;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1200;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_ENABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10|GPIO_PIN_11, GPIO_PIN_RESET);

  /*Configure GPIO pins : PB1 PB2 PB7 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PA10 PA11 */
  GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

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
