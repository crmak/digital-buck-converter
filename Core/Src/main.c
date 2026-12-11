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
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "pid.h"
#include <stdio.h>
#include <string.h>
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

/* USER CODE BEGIN PV */
static PID_t pid_buck;
static volatile uint16_t adc_raw = 0;
static volatile float vout_measured = 0.0f;   // 实测 VOUT（V）
static volatile float duty_target = 0.0f;      // 目标占空比（0~1）
static volatile float pid_out = 0.0f;          // PID 原始输出
static volatile uint8_t  protect_flag = 0;     // 保护标志

#define VREF_ADC       3.3f        // ADC 参考电压（VDDA）
#define ADC_FS         4095.0f     // 12bit 满量程
#define FB_DIV         0.224f    // 分压比 实测 R1=8.49kΩ, R2=2.45kΩ → 2.45/(8.49+2.45)=0.224
#define VOUT_TARGET    5.0f        // 目标电压
#define VOUT_OVP 6.5f    // 超过 6.5V 触发保护，防止过冲
#define DUTY_MIN       0.10f       // 占空比下限 10%
#define DUTY_MAX       0.50f       // 占空比上限 50%（关键！防止 VOUT>6V 导致 MCP6002 超共模）
#define SOFT_START_STEP 0.005f  // 1 秒到 5V（温和）
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// 串口重定向（printf → USART1）
int _write(int file, char *ptr, int len)
{
  HAL_UART_Transmit(&huart1, (uint8_t*)ptr, len, 100);
  return len;
}

// 1ms 定时中断回调
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM2)
  {
    // 1. 读取 ADC（VOUT 反馈）
    HAL_ADC_Start(&hadc1);
    adc_raw = HAL_ADC_GetValue(&hadc1);

    // 2. 换算 VOUT：V = adc/4095 × 3.3 / 0.248
    vout_measured = (float)adc_raw / ADC_FS * VREF_ADC / FB_DIV;

    // 3. 过压保护（VOUT > 5.5V 立即关断 PWM）
    if (vout_measured > VOUT_OVP)
    {
      protect_flag = 1;
      HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
      return;
    }

    // 4. PID 计算（反馈 = 实测 VOUT）
    pid_out = PID_Update(&pid_buck, vout_measured);
    duty_target = pid_out;

    // 5. 更新占空比（0~1 → CCR 0~719）
    uint32_t ccr = (uint32_t)(duty_target * 719.0f);
    if (ccr > 719) ccr = 719;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr);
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
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  // ===== 闭环程序（方案 A：TIM2 1ms 中断采样 + PID）=====
  // TIM1 PWM 启动（CH1 只有 PA8 输出）
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);

  // TIM2 定时中断启动（1ms，读 ADC + PID）
  HAL_TIM_Base_Start_IT(&htim2);

  // ADC 校准（F1 系列建议）
  HAL_ADCEx_Calibration_Start(&hadc1);

  // PID 初始化（初始参数，后续整定）
  PID_Init(&pid_buck, 0.2f, 0.005f, 0.0f, 0.001f, DUTY_MIN, DUTY_MAX);
  PID_Reset(&pid_buck);  // ★ 关键：清零 I 项累积，软启动前必须
  PID_SetTarget(&pid_buck, VOUT_TARGET);

  // 串口初始化打印
  printf("\r\n=== Buck 闭环启动 ===\r\n");
  printf("目标电压: %.2fV\r\n", VOUT_TARGET);
  printf("PID: Kp=0.5 Ki=0.02 Kd=0\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // 软启动：目标电压斜坡上升（每 1ms +0.02V，约 250ms 到 5V）
    static float soft_target = 0.0f;
    if (soft_target < VOUT_TARGET)
    {
      soft_target += SOFT_START_STEP;
      if (soft_target > VOUT_TARGET) soft_target = VOUT_TARGET;
      PID_SetTarget(&pid_buck, soft_target);
    }

    // 过压保护后提示
    if (protect_flag)
    {
    	static uint32_t ovp_cnt = 0;
    	  if (++ovp_cnt >= 2000)   // 2 秒后自动恢复
    	  {
    	    protect_flag = 0;
    	    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    	    PID_Reset(&pid_buck);
    	    soft_target = 0.0f;
    	    ovp_cnt = 0;
    	    printf("OVP recovered, PWM restart\r\n");
    	  }
    	 HAL_Delay(1);

    }


    // 调试打印（每 500ms 一次）
    static uint32_t print_cnt = 0;
    if (++print_cnt >= 500)
    {
      print_cnt = 0;
      printf("VOUT=%.3fV  Duty=%.3f  PID=%.3f  Raw=%u\r\n",
             vout_measured, duty_target, pid_out, adc_raw);
    }
    HAL_Delay(1);
    /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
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
