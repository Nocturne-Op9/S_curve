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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    uint32_t arr_slow;
    uint32_t arr_fast;
    uint32_t ramp_steps;

    uint32_t total_steps;
    uint32_t arr_cur;

    uint32_t ramp_eff;

    uint32_t v_slow_q16;
    uint32_t v_fast_q16;
    uint32_t v_diff_q16;
} Ramp_t;

typedef struct {
    uint32_t x_steps;
    uint32_t y_steps;
    uint32_t z_steps;

    uint32_t major_steps;
    uint32_t major_count;

    int32_t err_x;
    int32_t err_y;
    int32_t err_z;

    uint8_t x_en;
    uint8_t y_en;
    uint8_t z_en;
} BresenhamMotion_t;

volatile BresenhamMotion_t bres;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define STEPS_PER_REV   (1600U)

#define BELT_PITCH_MM        (3.0f)    // GT2면 2.0mm
#define PULLEY_TEETH         (20.0f)   // 예: 20T, 30T 등

#define X_STEP_GPIO_PORT   GPIOD
#define X_STEP_PIN         GPIO_PIN_12

#define Y1_STEP_GPIO_PORT  GPIOA
#define Y1_STEP_PIN        GPIO_PIN_6

#define Y2_STEP_GPIO_PORT  GPIOA
#define Y2_STEP_PIN        GPIO_PIN_0

#define Z_STEP_GPIO_PORT   GPIOA
#define Z_STEP_PIN         GPIO_PIN_5

#define STEP_PULSE_NOP     80U

#define TIM2_TICK_HZ        (1000000U)

#define SCURVE_Q            (16U)
#define SCURVE_ONE_Q16      (65535U)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

TIM_HandleTypeDef htim2;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
volatile int32_t cur_x_mm = 0;
volatile int32_t cur_y_mm = 0;
volatile int32_t cur_z_mm = 0;

volatile int32_t pending_dx_mm = 0;
volatile int32_t pending_dy_mm = 0;
volatile int32_t pending_dz_mm = 0;

volatile uint8_t move_in_progress = 0;

/*가속을 위한 변수*/
volatile Ramp_t ramp_x = { .arr_slow=1999, .arr_fast=199, .ramp_steps=400 }; // 249, 400
volatile Ramp_t ramp_y = { .arr_slow=1999, .arr_fast=199, .ramp_steps=400 };
volatile Ramp_t ramp_z = { .arr_slow=1999, .arr_fast=199, .ramp_steps=400 };

volatile uint8_t target_valid   = 0;   // 적재용 좌표 저장 완료
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
static inline uint32_t mm_to_steps(float mm);
static inline void step_pulse(GPIO_TypeDef *port, uint16_t pin);
static void bresenham_start_move(int32_t dx_mm, int32_t dy_mm, int32_t dz_mm);
void MoveToXYZ_mm(int32_t x_mm, int32_t y_mm, int32_t z_mm);

static inline void tim_set_arr_ccr(TIM_HandleTypeDef *htim, uint32_t arr);
static inline void ramp_prepare(volatile Ramp_t *r, uint32_t total_steps);
static inline void ramp_update_scurve(volatile Ramp_t *r, uint32_t step_now, TIM_HandleTypeDef *htim);
static inline uint32_t scurve_smoothstep_q16(uint32_t u_q16);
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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  // Y1
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, GPIO_PIN_RESET);  // ena
  // Y2
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_2, GPIO_PIN_RESET);  // ena
  // X
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, GPIO_PIN_RESET);  // ena
  // Z
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_6, GPIO_PIN_RESET);  // ena

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  htim2.Init.Prescaler = 15;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 1999;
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

  /* USER CODE END TIM2_Init 2 */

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0|GPIO_PIN_5|GPIO_PIN_6, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12|GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_3
                          |GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_2, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA0 PA5 PA6 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_5|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PD12 PD0 PD1 PD3
                           PD4 PD5 PD6 PD7 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_3
                          |GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : PG2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static inline uint32_t mm_to_steps(float mm)
{
    const float mm_per_rev   = (BELT_PITCH_MM * PULLEY_TEETH);
    const float steps_per_mm = ((float)STEPS_PER_REV) / mm_per_rev;
    float steps_f = mm * steps_per_mm;

    uint32_t steps = (uint32_t)(steps_f + 0.5f);
    if (steps == 0) steps = 1;
    return steps;
}

static inline void step_pulse(GPIO_TypeDef *port, uint16_t pin)
{
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);

    for (volatile uint32_t i = 0; i < STEP_PULSE_NOP; i++)
    {
        __NOP();
    }

    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
}

static void bresenham_start_move(int32_t dx_mm, int32_t dy_mm, int32_t dz_mm)
{
    uint32_t sx = (dx_mm == 0) ? 0U : mm_to_steps((float)((dx_mm > 0) ? dx_mm : -dx_mm));
    uint32_t sy = (dy_mm == 0) ? 0U : mm_to_steps((float)((dy_mm > 0) ? dy_mm : -dy_mm));
    uint32_t sz = (dz_mm == 0) ? 0U : mm_to_steps((float)((dz_mm > 0) ? dz_mm : -dz_mm));

    if ((sx == 0U) && (sy == 0U) && (sz == 0U))
    {
        move_in_progress = 0;
        return;
    }

    // 방향 설정
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_5, (dx_mm > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET); // X DIR
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_1, (dy_mm > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET); // Y1 DIR
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_3, (dy_mm > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET); // Y2 DIR
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_7, (dz_mm > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET); // Z DIR

    bres.x_steps = sx;
    bres.y_steps = sy;
    bres.z_steps = sz;

    bres.major_steps = sx;
    if (sy > bres.major_steps) bres.major_steps = sy;
    if (sz > bres.major_steps) bres.major_steps = sz;

    bres.major_count = 0;

    bres.err_x = 0;
    bres.err_y = 0;
    bres.err_z = 0;

    bres.x_en = (sx > 0U);
    bres.y_en = (sy > 0U);
    bres.z_en = (sz > 0U);

    ramp_prepare(&ramp_x, bres.major_steps);
    tim_set_arr_ccr(&htim2, ramp_x.arr_cur);

    __HAL_TIM_SET_COUNTER(&htim2, 0);
    HAL_TIM_Base_Start_IT(&htim2);
}

void MoveToXYZ_mm(int32_t x_mm, int32_t y_mm, int32_t z_mm)
{
    if (move_in_progress) return;

    int32_t dx_mm = x_mm - cur_x_mm;
    int32_t dy_mm = y_mm - cur_y_mm;
    int32_t dz_mm = z_mm - cur_z_mm;

    pending_dx_mm = dx_mm;
    pending_dy_mm = dy_mm;
    pending_dz_mm = dz_mm;

    move_in_progress = 1;

    bresenham_start_move(dx_mm, dy_mm, dz_mm);
}

// 가속 함수
static inline void tim_set_arr_ccr(TIM_HandleTypeDef *htim, uint32_t arr)
{
    __HAL_TIM_SET_AUTORELOAD(htim, arr);
}

static inline uint32_t scurve_smoothstep_q16(uint32_t u_q16)
{
    if (u_q16 >= SCURVE_ONE_Q16) return SCURVE_ONE_Q16;

    uint64_t u  = u_q16;
    uint64_t u2 = (u * u) >> SCURVE_Q;
    uint64_t u3 = (u2 * u) >> SCURVE_Q;

    uint64_t y = (3U * u2) - (2U * u3);

    if (y > SCURVE_ONE_Q16) y = SCURVE_ONE_Q16;
    return (uint32_t)y;
}

static inline void ramp_prepare(volatile Ramp_t *r, uint32_t total_steps)
{
    r->total_steps = total_steps;
    r->arr_cur = r->arr_slow;

    r->ramp_eff = r->ramp_steps;

    if (r->ramp_eff > 0U && total_steps <= (2U * r->ramp_eff))
    {
        r->ramp_eff = total_steps / 2U;
    }

    /*
     * ARR를 직접 S-curve 보간하지 않고,
     * 실제 step frequency를 S-curve 보간한 뒤 ARR로 변환함.
     *
     * freq = TIM2_TICK_HZ / (ARR + 1)
     */
    r->v_slow_q16 = (uint32_t)(((uint64_t)TIM2_TICK_HZ << SCURVE_Q) / (uint64_t)(r->arr_slow + 1U));
    r->v_fast_q16 = (uint32_t)(((uint64_t)TIM2_TICK_HZ << SCURVE_Q) / (uint64_t)(r->arr_fast + 1U));

    if (r->v_fast_q16 > r->v_slow_q16)
        r->v_diff_q16 = r->v_fast_q16 - r->v_slow_q16;
    else
        r->v_diff_q16 = 0U;
}

static inline void ramp_update_scurve(volatile Ramp_t *r, uint32_t step_now, TIM_HandleTypeDef *htim)
{
    uint32_t N = r->total_steps;
    uint32_t R = r->ramp_eff;

    if (N == 0U) return;

    if (R == 0U || r->v_diff_q16 == 0U)
    {
        if (r->arr_cur != r->arr_fast)
        {
            r->arr_cur = r->arr_fast;
            tim_set_arr_ccr(htim, r->arr_cur);
        }
        return;
    }

    uint32_t scale_q16;

    if (step_now <= R)
    {
        /*
         * 가속 구간
         * slow speed -> fast speed
         */
        uint32_t u_q16 = (uint32_t)(((uint64_t)step_now * SCURVE_ONE_Q16) / R);
        scale_q16 = scurve_smoothstep_q16(u_q16);
    }
    else if (step_now >= (N - R))
    {
        /*
         * 감속 구간
         * fast speed -> slow speed
         */
        uint32_t remain = N - step_now;
        uint32_t u_q16 = (uint32_t)(((uint64_t)remain * SCURVE_ONE_Q16) / R);
        scale_q16 = scurve_smoothstep_q16(u_q16);
    }
    else
    {
        /*
         * 정속 구간
         */
        scale_q16 = SCURVE_ONE_Q16;
    }

    uint32_t v_cur_q16 = r->v_slow_q16 +
        (uint32_t)(((uint64_t)r->v_diff_q16 * scale_q16) / SCURVE_ONE_Q16);

    if (v_cur_q16 == 0U) return;

    uint32_t arr = (uint32_t)((((uint64_t)TIM2_TICK_HZ << SCURVE_Q) / v_cur_q16) - 1U);

    if (arr < r->arr_fast) arr = r->arr_fast;
    if (arr > r->arr_slow) arr = r->arr_slow;

    if (arr != r->arr_cur)
    {
        r->arr_cur = arr;
        tim_set_arr_ccr(htim, arr);
    }
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
	  osDelay(1000);
	  MoveToXYZ_mm(0, 0, 0);	// 시작(초기위치)
	  while (move_in_progress) {
		  osDelay(1);
	  }
	  osDelay(500);

	  MoveToXYZ_mm(200, 300, 150);	// 목표 위치
	  while (move_in_progress) {
		  osDelay(1);
	  }
	  osDelay(1000);
  }
  /* USER CODE END 5 */
}

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
  if (htim->Instance == TIM2 && move_in_progress)
  {
	  if (bres.major_count >= bres.major_steps)
	  {
		  HAL_TIM_Base_Stop_IT(&htim2);

		  cur_x_mm += pending_dx_mm;
		  cur_y_mm += pending_dy_mm;
		  cur_z_mm += pending_dz_mm;

		  pending_dx_mm = 0;
		  pending_dy_mm = 0;
		  pending_dz_mm = 0;

		  move_in_progress = 0;
		  return;
	  }

	  bres.major_count++;

	  ramp_update_scurve(&ramp_x, bres.major_count, &htim2);

	  if (bres.x_en)
	  {
		  bres.err_x += bres.x_steps;
		  if (bres.err_x >= (int32_t)bres.major_steps)
		  {
			  bres.err_x -= bres.major_steps;
			  step_pulse(X_STEP_GPIO_PORT, X_STEP_PIN);
		  }
	  }

	  if (bres.y_en)
	  {
		  bres.err_y += bres.y_steps;
		  if (bres.err_y >= (int32_t)bres.major_steps)
		  {
			  bres.err_y -= bres.major_steps;
			  step_pulse(Y1_STEP_GPIO_PORT, Y1_STEP_PIN);
			  step_pulse(Y2_STEP_GPIO_PORT, Y2_STEP_PIN);
		  }
	  }

	  if (bres.z_en)
	  {
		  bres.err_z += bres.z_steps;
		  if (bres.err_z >= (int32_t)bres.major_steps)
		  {
			  bres.err_z -= bres.major_steps;
			  step_pulse(Z_STEP_GPIO_PORT, Z_STEP_PIN);
		  }
	  }
	  return;
  }
  /* USER CODE END Callback 1 */
}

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

#ifdef  USE_FULL_ASSERT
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
