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
#include "arm_math.h"
#include "fxp_trig.h"
#include "transformation.h"

#define _USE_MATH_DEFINES  // For M_PI on Windows
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* DUAL_CORE_BOOT_SYNC_SEQUENCE: Define for dual core boot synchronization    */
/*                             demonstration code based on hardware semaphore */
/* This define is present in both CM7/CM4 projects                            */
/* To comment when developping/debugging on a single core                     */
#define DUAL_CORE_BOOT_SYNC_SEQUENCE

#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
#ifndef HSEM_ID_0
#define HSEM_ID_0 (0U) /* HW semaphore 0*/
#endif
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;

/* USER CODE BEGIN PV */
uint32_t diff_time = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// Convert between float and Q16.16 vector types
static Vec5FXP vec5f_to_fxp(const Vec5F *v) {
  Vec5FXP out;
  for (int i = 0; i < 5; i++) {
    out.data[i] = float_to_fxp((double)v->data[i]);
  }
  return out;
}

static Vec5F vec5fxp_to_f(const Vec5FXP *v) {
  Vec5F out;
  for (int i = 0; i < 5; i++) {
    out.data[i] = (float)fxp_to_float(v->data[i]);
  }
  return out;
}


// Generate random float in range [min, max]
static float random_float(float min, float max) {
  return min + ((float)rand() / (float)RAND_MAX) * (max - min);
}
// Generate random angle with quantization (simulating 18-bit alpha, 16-bit
// beta)
static float random_alpha_quantized(void) {
  // 18-bit: 2^18 = 262144 steps, range [0, 2*PI]
  const int steps = 262144;
  const float step_size = 2.0f * M_PI / steps;
  int quantized = rand() % steps;
  return quantized * step_size;
}

static float random_beta_quantized(void) {
  // 16-bit: 2^16 = 65536 steps, range [0, 2*PI]
  const int steps = 65536;
  const float step_size = 2.0f * M_PI / steps;
  int quantized = rand() % steps;
  return quantized * step_size;
}

// Generate random vector with various distributions
static Vec5F random_vector_uniform(float min, float max) {
  Vec5F vec;
  for (int i = 0; i < 5; i++) {
    vec.data[i] = random_float(min, max);
  }
  return vec;
}
static Vec5F random_vector_normalized(void) {
  Vec5F vec = random_vector_uniform(-1.0f, 1.0f);
  // Normalize to unit sphere
  float norm = 0.0f;
  for (int i = 0; i < 5; i++) {
    norm += vec.data[i] * vec.data[i];
  }
  norm = sqrtf(norm);
  if (norm > 1e-9f) {
    for (int i = 0; i < 5; i++) {
      vec.data[i] /= norm;
    }
  }
  return vec;
}

// Helper function to calculate maximum absolute error between two vectors
static float max_abs_error_vec5f(const Vec5F* a, const Vec5F* b) {
  float max_error = 0.0f;
  for (int i = 0; i < 5; i++) {
    float error = fabsf(a->data[i] - b->data[i]);
    if (error > max_error) {
      max_error = error;
    }
  }
  return max_error;
}

// Helper function to calculate relative error
static float relative_error_vec5f(const Vec5F* ref, const Vec5F* b) {
  // len(ref - b) / len(ref)
  float ref_norm = Vec5F_2norm(*ref);
  if (ref_norm < 1e-9f) {
    // Avoid division by zero
    ref_norm = 1e-9f;
  }
  Vec5F diff = Vec5F_sub(*ref, *b);
  float diff_norm = Vec5F_2norm(diff);
  return diff_norm / ref_norm;
}

// FXP Monte Carlo accuracy vs float reference
void test_fxp_transformation_monte_carlo(void) {

  const int num_tests = 5000;
//  const float abs_tol = 1e-2f;
//  const float rel_tol = 1e-2f;

  srand(123);

  float max_abs_err_s2r = 0.0f, max_abs_err_r2s = 0.0f, max_abs_err_round = 0.0f;
  float sum_abs_err_s2r = 0.0f, sum_abs_err_r2s = 0.0f, sum_abs_err_round = 0.0f;
  float max_rel_err_s2r = 0.0f, max_rel_err_r2s = 0.0f, max_rel_err_round = 0.0f;
  float sum_rel_err_s2r = 0.0f, sum_rel_err_r2s = 0.0f, sum_rel_err_round = 0.0f;
  float worst_alpha = 0.0f, worst_beta = 0.0f;
  Vec5F worst_input = {{0}};

  for (int i = 0; i < num_tests; i++) {
    // Angles within [0, 2PI) as required by FastSin_FXP contract
    float alpha = random_alpha_quantized();
    float beta = random_beta_quantized();
    q15_t alpha_q15 = (double)alpha/2/M_PI*32768;
    q15_t beta_q15 = (double)beta/2/M_PI*32768;

    // Keep vector magnitudes reasonable to avoid overflow accumulation
    Vec5F vec;
    if (i % 3 == 0)
      vec = random_vector_uniform(-10.0f, 10.0f);
    else if (i % 3 == 1)
      vec = random_vector_uniform(-1.0f, 1.0f);
    else
      vec = random_vector_normalized();

    // Reference (float)
    Vec5F ref_s2r = StatorToRotor(vec, alpha, beta);
    Vec5F ref_r2s = RotorToStator(vec, alpha, beta);

    // FXP
    Vec5FXP vec_fxp = vec5f_to_fxp(&vec);
    Vec5FXP fxp_s2r = StatorToRotorFXP(vec_fxp, alpha_q15, beta_q15);
    Vec5FXP fxp_r2s = RotorToStatorFXP(vec_fxp, alpha_q15, beta_q15);
    Vec5F got_s2r = vec5fxp_to_f(&fxp_s2r);
    Vec5F got_r2s = vec5fxp_to_f(&fxp_r2s);

        float err_s2r = max_abs_error_vec5f(&ref_s2r, &got_s2r);
        float err_r2s = max_abs_error_vec5f(&ref_r2s, &got_r2s);
        float rel_s2r = relative_error_vec5f(&ref_s2r, &got_s2r);
        float rel_r2s = relative_error_vec5f(&ref_r2s, &got_r2s);
    if (err_s2r > max_abs_err_s2r) max_abs_err_s2r = err_s2r;
    if (err_r2s > max_abs_err_r2s) max_abs_err_r2s = err_r2s;
    sum_abs_err_s2r += err_s2r;
    sum_abs_err_r2s += err_r2s;
        if (rel_s2r > max_rel_err_s2r) max_rel_err_s2r = rel_s2r;
        if (rel_r2s > max_rel_err_r2s) max_rel_err_r2s = rel_r2s;
        sum_rel_err_s2r += rel_s2r;
        sum_rel_err_r2s += rel_r2s;

    // Assertion per iteration keeps test strict yet robust
//    TEST_ASSERT_TRUE(err_s2r <= abs_tol ||
//                     relative_error_vec5f(&ref_s2r, &got_s2r) <= rel_tol);
//    TEST_ASSERT_TRUE(err_r2s <= abs_tol ||
//                     relative_error_vec5f(&ref_r2s, &got_r2s) <= rel_tol);

        // Round-trip: vec -> rotor(FXP) -> back(FXP) should match original vec
        Vec5FXP fxp_rotor = StatorToRotorFXP(vec_fxp, alpha_q15, beta_q15);
        Vec5FXP fxp_back = RotorToStatorFXP(fxp_rotor, alpha_q15, beta_q15);
        Vec5F got_back = vec5fxp_to_f(&fxp_back);
        float err_round = max_abs_error_vec5f(&vec, &got_back);
        float rel_round = relative_error_vec5f(&vec, &got_back);
        if (err_round > max_abs_err_round) {
          max_abs_err_round = err_round;
          worst_alpha = alpha;
          worst_beta = beta;
          worst_input = vec;
        }
        sum_abs_err_round += err_round;
        if (rel_round > max_rel_err_round) max_rel_err_round = rel_round;
        sum_rel_err_round += rel_round;
//        TEST_ASSERT_TRUE(err_round <= abs_tol ||
//          relative_error_vec5f(&vec, &got_back) <= rel_tol);
  }

  printf("\n=== FXP Monte Carlo Accuracy ===\n");
  printf("Tests: %d\n", num_tests);
  printf("S2R: max abs err=%.2e, avg abs err=%.2e\n", max_abs_err_s2r,
         sum_abs_err_s2r / num_tests);
    printf("S2R: max rel err=%.2e, avg rel err=%.2e\n", max_rel_err_s2r,
      sum_rel_err_s2r / num_tests);
    printf("R2S: max abs err=%.2e, avg abs err=%.2e\n", max_abs_err_r2s,
      sum_abs_err_r2s / num_tests);
    printf("R2S: max rel err=%.2e, avg rel err=%.2e\n\n", max_rel_err_r2s,
      sum_rel_err_r2s / num_tests);
    printf("Round-trip: max abs err=%.2e, avg abs err=%.2e\n", max_abs_err_round,
      sum_abs_err_round / num_tests);
    printf("Round-trip: max rel err=%.2e, avg rel err=%.2e\n", max_rel_err_round,
      sum_rel_err_round / num_tests);
      printf("Worst case at alpha=%.6f, beta=%.6f, input=[%.6f, %.6f, %.6f, %.6f, %.6f]\n\n",
        worst_alpha, worst_beta,
        worst_input.data[0], worst_input.data[1], worst_input.data[2],
        worst_input.data[3], worst_input.data[4]);
  HAL_Delay(10);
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
/* USER CODE BEGIN Boot_Mode_Sequence_0 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
  int32_t timeout;
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_0 */

  /* Enable the CPU Cache */

  /* Enable I-Cache---------------------------------------------------------*/
  SCB_EnableICache();

  /* Enable D-Cache---------------------------------------------------------*/
  SCB_EnableDCache();

/* USER CODE BEGIN Boot_Mode_Sequence_1 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
  /* Wait until CPU2 boots and enters in stop mode or timeout*/
  timeout = 0xFFFF;
  while((__HAL_RCC_GET_FLAG(RCC_FLAG_D2CKRDY) != RESET) && (timeout-- > 0));
  if ( timeout < 0 )
  {
  Error_Handler();
  }
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_1 */
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();
/* USER CODE BEGIN Boot_Mode_Sequence_2 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
/* When system initialization is finished, Cortex-M7 will release Cortex-M4 by means of
HSEM notification */
/*HW semaphore Clock enable*/
__HAL_RCC_HSEM_CLK_ENABLE();
/*Take HSEM */
HAL_HSEM_FastTake(HSEM_ID_0);
/*Release HSEM in order to notify the CPU2(CM4)*/
HAL_HSEM_Release(HSEM_ID_0,0);
/* wait until CPU2 wakes up from stop mode */
timeout = 0xFFFF;
while((__HAL_RCC_GET_FLAG(RCC_FLAG_D2CKRDY) == RESET) && (timeout-- > 0));
if ( timeout < 0 )
{
Error_Handler();
}
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_2 */

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  /* USER CODE BEGIN 2 */
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);
  BSP_LED_Init(LED_YELLOW);
  BSP_LED_Init(LED_RED);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 921600;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  test_fxp_transformation_monte_carlo();
  const float alpha1 = M_PI / 3.0f;
  const float beta1 = M_PI / 4.0f;
  const float alpha2 = 2.0f * M_PI / 3.0f;
  const float beta2 = 4.0f * M_PI / 5.0f;
  Vec5F test_vec = {{1.0f, 2.0f, 3.0f, 4.0f, 5.0f}};
  uint32_t start_time=0, end_time=0;
	#define REPEAT_10(X) X X X X X X X X X X
	#define REPEAT_5(X) X X X X X
  volatile Vec5FXP test_vec_fxp = vec5f_to_fxp(&test_vec);
  q15_t alpha1_q15 = (double)alpha1/2/M_PI*32768;
  q15_t beta1_q15 = (double)beta1/2/M_PI*32768;
  q15_t alpha2_q15 = (double)alpha2/2/M_PI*32768;
  q15_t beta2_q15 = (double)beta2/2/M_PI*32768;
  volatile Vec5FXP s2r_fxp_res1, r2s_fxp_res1, s2r_fxp_res2, r2s_fxp_res2;
  while (1)
  {
    start_time = HAL_GetTick();
    for (int i=0; i<50000; i++)
    {
//    	REPEAT_5(
    		s2r_fxp_res1 = StatorToRotorFXP(test_vec_fxp, alpha1_q15, beta1_q15);
    		r2s_fxp_res1 = RotorToStatorFXP(test_vec_fxp, alpha1_q15, beta1_q15);
    		s2r_fxp_res2 = StatorToRotorFXP(test_vec_fxp, alpha2_q15, beta2_q15);
    		r2s_fxp_res2 = RotorToStatorFXP(test_vec_fxp, alpha2_q15, beta2_q15);
//    	)
    }
    end_time = HAL_GetTick();
    diff_time = end_time - start_time; // about 270

    (void)s2r_fxp_res1;
    (void)r2s_fxp_res1;
    (void)s2r_fxp_res2;
    (void)r2s_fxp_res2;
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_DIRECT_SMPS_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 37;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 5;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 4096;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USB_OTG_FS_PWR_EN_GPIO_Port, USB_OTG_FS_PWR_EN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : PC1 PC4 PC5 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA1 PA2 PA7 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OTG_FS_PWR_EN_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_PWR_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_OTG_FS_PWR_EN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OTG_FS_OVCR_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_OVCR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OTG_FS_OVCR_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PA8 PA11 PA12 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_11|GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG1_FS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PG11 PG13 */
  GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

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
