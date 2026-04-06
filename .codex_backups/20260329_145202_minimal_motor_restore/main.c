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
#include "can.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor_ctrl.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR_SPEED_TEST_SPEED_RAD_PER_SEC 2.0f
#define MOTOR_SPEED_TEST_CURRENT_LIMIT_A   3.0f
#define MOTOR_SPEED_TEST_RUN_HOLD_MS       3000U
#define MOTOR_SPEED_TEST_STOP_HOLD_MS      1500U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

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

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_CAN_Init();
  /* USER CODE BEGIN 2 */
  /* GPIO 和 CAN 就绪后，再初始化电机控制封装。 */
  motor_ctrl_init();
  /* 小测试程序：按“正转 -> 停 -> 反转 -> 停”循环验证速度环。
     第二个参数就是限流值，首次上板建议先保持小电流。 */
  motor_ctrl_start_speed_test(MOTOR_SPEED_TEST_SPEED_RAD_PER_SEC,
                              MOTOR_SPEED_TEST_CURRENT_LIMIT_A,
                              MOTOR_SPEED_TEST_RUN_HOLD_MS,
                              MOTOR_SPEED_TEST_STOP_HOLD_MS);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint8_t blue_fast_blink;
    uint8_t blue_on;
    uint8_t blue_slow_blink;
    uint8_t green_on;
    uint32_t now;
    uint8_t red_on;
    uint8_t rx_recent;

    /* USER CODE END WHILE */
    // HAL_GPIO_WritePin(GPIOH, GPIO_PIN_10, GPIO_PIN_SET);      //蓝灯
    // HAL_Delay(1000);
    // HAL_GPIO_WritePin(GPIOH, GPIO_PIN_10, GPIO_PIN_RESET);
    // HAL_Delay(1000);
    // HAL_GPIO_WritePin(GPIOH, GPIO_PIN_11, GPIO_PIN_SET);      //绿灯
    // HAL_Delay(1000);
    // HAL_GPIO_WritePin(GPIOH, GPIO_PIN_11, GPIO_PIN_RESET);
    // HAL_Delay(1000);
    // HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12, GPIO_PIN_SET);      //红灯
    // HAL_Delay(1000);
    // HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12, GPIO_PIN_RESET);
    // HAL_Delay(1000);

    /* USER CODE BEGIN 3 */
    /* 这里执行周期性的 CAN 诊断，以及可选的电机测试发送逻辑。 */
    motor_ctrl_task();
    now = HAL_GetTick();
    rx_recent = g_motor_rx_seen && ((now - g_motor_last_rx_tick) < 1000U);
    blue_slow_blink = ((now / 300U) & 0x01U) != 0U;
    blue_fast_blink = ((now / 120U) & 0x01U) != 0U;
    green_on = rx_recent;
    blue_on = ((g_motor_run_mode == 2U) && (g_motor_pattern == 2U)) ? 1U : 0U;
    red_on = 0U;

    /* RGB 指示灯含义：
       红灯 = CAN 控制器报错、发送邮箱卡住，或电机上报故障位非 0
       绿灯 = 最近收到了电机反馈/参数响应
       蓝灯 = 已经进入“速度模式 + Motor 运行态”
       所以：
       绿灯 = 总线通，但电机还没真正进入运行态
       青灯 = 总线通，且已经进入速度运行态
       紫灯 = 故障 */
    if ((g_can_error_flags != HAL_CAN_ERROR_NONE) || (g_motor_fault_bits != 0U)) {
      red_on = 1U;
    } else if ((g_can_tx_stalled != 0U) ||
               (g_motor_safety_trip_reason == MOTOR_CTRL_TRIP_TX_STALL)) {
      red_on = blue_slow_blink;
    }

    if (g_motor_output_blocked != 0U) {
      red_on = blue_fast_blink;
      blue_on = blue_fast_blink;
    } else if ((blue_on == 0U) && (g_motor_speed_test_enabled != 0U) &&
               (g_motor_setup_stage != MOTOR_CTRL_SETUP_READY)) {
      blue_on = blue_slow_blink;
    }

    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12, red_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_11, green_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_10, blue_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_Delay(5);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  /* HAL 回调里只做转发，协议解析逻辑集中放在 motor_ctrl.cpp。 */
  motor_ctrl_on_can_rx(hcan);
}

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
