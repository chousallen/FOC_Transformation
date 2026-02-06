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
#include "arm_math.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define REPEAT2(X) X X
#define REPEAT10(X) X X X X X X X X X X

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

// #define TABLE_SIZE 16384

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
/* USER CODE BEGIN PFP */
// q15_t arm_sin_table[TABLE_SIZE];
// q15_t arm_cos_table[TABLE_SIZE];
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// SIMD-optimized 5x5 matrix * 5x1 vector multiplication
void simd_mat5x5_vec5_mult_q15(const q15_t *mat, const q15_t *vec, q15_t *result)
{
  q31_t vec01, vec23, vec4;
  q31_t mat01, mat23;
  q63_t sum;
  
  // Pre-load vector elements packed as q31 (2x q15)
  vec01 = read_q15x2((q15_t *)&vec[0]);  // vec[0] | vec[1]
  vec23 = read_q15x2((q15_t *)&vec[2]);  // vec[2] | vec[3]
  vec4 = vec[4];
  
  // Process each row
  for(int i=0; i<5; i++)
  {
    const q15_t *mat_row = &mat[i*5];
    
    // Load matrix row elements
    mat01 = read_q15x2((q15_t *)&mat_row[0]);  // mat[0] | mat[1]
    mat23 = read_q15x2((q15_t *)&mat_row[2]);  // mat[2] | mat[3]
    
    // SIMD multiply-accumulate: mat[0]*vec[0] + mat[1]*vec[1]
    sum = __SMLALD(mat01, vec01, 0);
    
    // SIMD multiply-accumulate: mat[2]*vec[2] + mat[3]*vec[3]
    sum = __SMLALD(mat23, vec23, sum);
    
    // Add last element: mat[4]*vec[4]
    sum += ((q31_t)mat_row[4] * (q31_t)vec4);
    
    // Shift and store result
    result[i] = (q15_t)(sum >> 15);
  }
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
  BspCOMInit.BaudRate   = 115200;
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
  printf("Arm Math Library Test\n");
  
  /* Calculate array size for angle range */
  #define ANGLE_STEP 64  // 256/4
  #define NUM_SAMPLES ((INT16_MAX / ANGLE_STEP) + 1)
  
  /* Allocate arrays for calculations */
  q15_t angles[NUM_SAMPLES];
  q15_t sin_half[NUM_SAMPLES];
  q15_t cos_half[NUM_SAMPLES];
  q15_t sinVals[NUM_SAMPLES];
  q15_t cosVals[NUM_SAMPLES];
  q15_t cos_sq[NUM_SAMPLES];
  q15_t sin_sq[NUM_SAMPLES];
  
  /* Populate angle and half-angle arrays, calculate sin/cos */
  for(uint32_t idx=0; idx<NUM_SAMPLES; idx++)
  {
      angles[idx] = idx * ANGLE_STEP;
      q15_t ang_half = angles[idx] / 2;
      sin_half[idx] = arm_sin_q15(ang_half);
      cos_half[idx] = arm_cos_q15(ang_half);
  }
  
  /* Calculate sin(2x) = 2*sin(x)*cos(x) using SIMD */
  arm_mult_q15(sin_half, cos_half, sinVals, NUM_SAMPLES);
  arm_shift_q15(sinVals, 1, sinVals, NUM_SAMPLES); // multiply by 2
  
  /* Calculate cos(2x) = cos^2(x) - sin^2(x) using SIMD */
  arm_mult_q15(cos_half, cos_half, cos_sq, NUM_SAMPLES);
  arm_mult_q15(sin_half, sin_half, sin_sq, NUM_SAMPLES);
  arm_sub_q15(cos_sq, sin_sq, cosVals, NUM_SAMPLES);
  
  /* Print all results */
  for(uint32_t idx=0; idx<NUM_SAMPLES; idx++)
  {
      printf("sin(%d) = %d, cos(%d) = %d\n", angles[idx], sinVals[idx], angles[idx], cosVals[idx]);
      HAL_Delay(1); // Small delay to allow UART to process data
  }

  // Test speed of multiplication of q15
  q15_t a[2] = {1, 2}, b[2] = {3, 4}, tmp[2];
  volatile q15_t c[2];
  volatile uint32_t diff_time;
  diff_time = HAL_GetTick();
  for(int i=0; i<1000000; i++)
  {
    tmp[0] = (a[0] * b[0]) >> 15;
    tmp[1] = (a[1] * b[1]) >> 15;
    memcpy((void*)c, (void*)tmp, sizeof(tmp));
  }
  diff_time = HAL_GetTick() - diff_time; // 46ms
  
  diff_time = HAL_GetTick();
  for(int i=0; i<1000000; i++)
  {
    arm_mult_q15(a, b, tmp, 2);
    memcpy((void*)c, (void*)tmp, sizeof(tmp));
  }
  diff_time = HAL_GetTick() - diff_time; // 114ms

  // Test 5x5 matrix * 5x1 vector multiplication
  q15_t mat_data[25] = {
    100, 200, 300, 400, 500,
    150, 250, 350, 450, 550,
    200, 300, 400, 500, 600,
    250, 350, 450, 550, 650,
    300, 400, 500, 600, 700
  };
  
  q15_t vec_data[5] = {1000, 2000, 3000, 4000, 5000};
  q15_t tmp_result[5];
  volatile q15_t result_inline[5];    // Ground truth
  volatile q15_t result_simd[5];      // SIMD version
  volatile q15_t result_arm[5];       // ARM library version
  
  // Manual explicit multiplication INLINE: result[i] = sum(mat[i][j] * vec[j])
  // This is our GROUND TRUTH
  diff_time = HAL_GetTick();
  for(int iter=0; iter<1000000; iter++)
  {
    for(int i=0; i<5; i++)
    {
      q31_t sum = 0;
      for(int j=0; j<5; j++)
      {
        sum += ((q31_t)mat_data[i*5 + j] * (q31_t)vec_data[j]);
      }
      tmp_result[i] = (q15_t)(sum >> 15);
    }
    memcpy((void*)result_inline, (void*)tmp_result, sizeof(tmp_result));
  }
  diff_time = HAL_GetTick() - diff_time; // 493ms
  
  // SIMD-optimized manual implementation
  diff_time = HAL_GetTick();
  for(int iter=0; iter<1000000; iter++)
  {
    simd_mat5x5_vec5_mult_q15(mat_data, vec_data, tmp_result);
    memcpy((void*)result_simd, (void*)tmp_result, sizeof(tmp_result));
  }
  diff_time = HAL_GetTick() - diff_time; // 310ms
  
  // ARM matrix multiplication - Initialize structures ONCE before timing
  arm_matrix_instance_q15 mat_A, mat_B, mat_C;
  q15_t state_buffer[25]; // Temporary buffer for intermediate results
  
  // arm_mat_init only sets pointers and dimensions, doesn't touch data
  arm_mat_init_q15(&mat_A, 5, 5, mat_data);     // 5x5 matrix
  arm_mat_init_q15(&mat_B, 5, 1, vec_data);     // 5x1 vector
  arm_mat_init_q15(&mat_C, 5, 1, tmp_result);   // 5x1 result
  
  diff_time = HAL_GetTick();
  for(int iter=0; iter<1000000; iter++)
  {
    arm_mat_mult_q15(&mat_A, &mat_B, &mat_C, state_buffer);
    memcpy((void*)result_arm, (void*)tmp_result, sizeof(tmp_result));
  }
  diff_time = HAL_GetTick() - diff_time; // 1097ms
  
  // Compare all results against ground truth (inline manual)
  volatile uint32_t simd_matches = 0;
  volatile uint32_t arm_matches = 0;
  volatile int32_t simd_max_diff = 0;
  volatile int32_t arm_max_diff = 0;
  int32_t diff;
  
  for(int i=0; i<5; i++)
  {
    // Check SIMD version
    diff = (int32_t)result_inline[i] - (int32_t)result_simd[i];
    if(diff < 0) diff = -diff;
    if(diff > simd_max_diff) simd_max_diff = diff;
    if(result_inline[i] == result_simd[i]) simd_matches++;
    
    // Check ARM library version
    diff = (int32_t)result_inline[i] - (int32_t)result_arm[i];
    if(diff < 0) diff = -diff;
    if(diff > arm_max_diff) arm_max_diff = diff;
    if(result_inline[i] == result_arm[i]) arm_matches++;
  }
  
  // Test 5x5 matrix * 5x1 vector multiplication with 32-bit float
  float32_t mat_data_f32[25] = {
    100.0f, 200.0f, 300.0f, 400.0f, 500.0f,
    150.0f, 250.0f, 350.0f, 450.0f, 550.0f,
    200.0f, 300.0f, 400.0f, 500.0f, 600.0f,
    250.0f, 350.0f, 450.0f, 550.0f, 650.0f,
    300.0f, 400.0f, 500.0f, 600.0f, 700.0f
  };
  
  float32_t vec_data_f32[5] = {1000.0f, 2000.0f, 3000.0f, 4000.0f, 5000.0f};
  float32_t tmp_result_f32[5];
  volatile float32_t result_inline_f32[5];    // Ground truth
  volatile float32_t result_arm_f32[5];       // ARM library version
  
  // Manual explicit multiplication INLINE with float32
  diff_time = HAL_GetTick();
  for(int iter=0; iter<1000000; iter++)
  {
    for(int i=0; i<5; i++)
    {
      float32_t sum = 0.0f;
      for(int j=0; j<5; j++)
      {
        sum += mat_data_f32[i*5 + j] * vec_data_f32[j];
      }
      tmp_result_f32[i] = sum;
    }
    memcpy((void*)result_inline_f32, (void*)tmp_result_f32, sizeof(tmp_result_f32));
  }
  diff_time = HAL_GetTick() - diff_time; // 700ms
  
  // ARM matrix multiplication with float32
  arm_matrix_instance_f32 mat_A_f32, mat_B_f32, mat_C_f32;
  
  arm_mat_init_f32(&mat_A_f32, 5, 5, mat_data_f32);
  arm_mat_init_f32(&mat_B_f32, 5, 1, vec_data_f32);
  arm_mat_init_f32(&mat_C_f32, 5, 1, tmp_result_f32);
  
  diff_time = HAL_GetTick();
  for(int iter=0; iter<1000000; iter++)
  {
    arm_mat_mult_f32(&mat_A_f32, &mat_B_f32, &mat_C_f32);
    memcpy((void*)result_arm_f32, (void*)tmp_result_f32, sizeof(tmp_result_f32));
  }
  diff_time = HAL_GetTick() - diff_time; // 851ms
  
  // Compare float32 results
  volatile uint32_t arm_f32_matches = 0;
  volatile float32_t f32_max_diff = 0.0f;
  
  for(int i=0; i<5; i++)
  {
    float32_t diff_f32 = result_inline_f32[i] - result_arm_f32[i];
    if(diff_f32 < 0.0f) diff_f32 = -diff_f32;
    if(diff_f32 > f32_max_diff) f32_max_diff = diff_f32;
    if(diff_f32 < 0.01f) arm_f32_matches++; // Allow small floating point error
  }
  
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 75;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 5;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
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
