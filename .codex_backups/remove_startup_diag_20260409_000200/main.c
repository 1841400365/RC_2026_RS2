/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 位置闭环控制主程序 - 使用完整PID+解卷绕算法
  * 
  * 控制逻辑:
  * 1. 使用 motor_position 模块处理编码器解卷绕（多圈累计）
  * 2. 使用 position_ctrl 模块进行位置环PID控制
  * 3. 遥控器CH0: 增量式控制目标位置
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ax_sbus_c.h"
#include "motor_ctrl.h"
#include "motor_position.h"    /* 解卷绕算法 */
#include "position_ctrl.h"     /* 位置环PID */
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define POS_CTRL_DEADZONE       120     /* 摇杆死区：中位±120范围内不响应 */
#define POS_CTRL_SENSITIVITY    0.02f   /* 位置增量灵敏度：越小越慢，推满2秒约转1圈 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* 位置控制器实例 */
PositionController_t g_position_ctrl;

/* 解卷绕实例 */
MotorPosition_Unwrap g_motor_pos_unwrap;

/* 目标位置（多圈累计值） */
float g_target_position_rad = 0.0f;

/* 控制准入状态 */
uint8_t g_has_motor_feedback = 0U;   /* 是否已经拿到过电机反馈 */
uint8_t g_control_armed = 0U;        /* 是否允许进入位置闭环控制 */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Update_Target_Position_From_Remote(uint16_t sbus_ch0);
static uint8_t Get_Diag_Sbus_Ch0(uint16_t *sbus_ch0);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void) {
  /* USER CODE BEGIN 1 */
  uint16_t rc_channels[16];
  
  /* 定时器 */
  uint32_t last_control_tick = 0;   /* 位置控制周期 (1ms) */
  uint32_t last_motor_tick = 0;     /* 电机通信周期 (20ms) */
  uint32_t last_print_tick = 0;     /* 调试打印周期 (100ms) */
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
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_USART3_UART_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  /* 初始化串口调试 */
  HAL_UART_Transmit(&huart1, (uint8_t*)"\n=== 位置闭环+解卷绕控制 ===\n", 35, 100);
  
  /* 启动SBUS接收 */
  AX_SBUS_EnableRxIT();
  HAL_UART_Transmit(&huart1, (uint8_t*)"SBUS Ready\n", 11, 100);
  
  /* 初始化解卷绕算法 */
  motor_position_init(&g_motor_pos_unwrap);
  HAL_UART_Transmit(&huart1, (uint8_t*)"Motor Position Init OK\n", 23, 100);
  
  /* 初始化位置控制器 (PID) */
  position_ctrl_init(&g_position_ctrl);
  /* 设置PID参数: Kp=3.0, Ki=0.0, Kd=0.2, 积分上限=5.0, 输出上限=5.0 */
  position_ctrl_set_pid(&g_position_ctrl, 4.0f, 0.3f, 0.0f, 5.0f, 5.0f);
  HAL_UART_Transmit(&huart1, (uint8_t*)"Position Ctrl Init OK\n", 22, 100);
  
  /* 初始化电机控制 */
  motor_ctrl_init();
  HAL_UART_Transmit(&huart1, (uint8_t*)"Motor Init OK\n", 14, 100);
  
  HAL_UART_Transmit(&huart1, (uint8_t*)"System Ready!\n\n", 15, 100);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    
    /* ==========================================================
     * 1. 位置控制循环 (1ms周期)
     * ========================================================== */
    if (now - last_control_tick >= 1) {
      last_control_tick = now;

      /* 1.1 只有确认收到电机反馈后，才更新主循环内的解卷绕状态 */
      if (motor_ctrl_is_comm_ok(0)) {
        uint16_t raw_encoder = motor_ctrl_get_raw_encoder(0);  /* 获取电机0的编码器值 */

        if (g_has_motor_feedback == 0U) {
          motor_position_reset(&g_motor_pos_unwrap);
          g_has_motor_feedback = 1U;
        }

        motor_position_update(&g_motor_pos_unwrap, raw_encoder);

        /* 1.2 获取解卷绕后的位置（弧度） */
        float actual_position = motor_position_get_rad(&g_motor_pos_unwrap);

        /* 1.3 始终先更新反馈，让调试输出看到当前位置 */
        position_ctrl_update_feedback(&g_position_ctrl, actual_position);

        /* 1.4 电机未就绪前，不允许遥控器驱动闭环 */
        if (g_control_armed == 0U) {
          g_target_position_rad = actual_position;
          position_ctrl_set_target(&g_position_ctrl, g_target_position_rad);
          g_position_ctrl.output_vel = 0.0f;

          if (motor_ctrl_is_motor_ready(0)) {
            g_control_armed = 1U;
          }
        } else {
          /* 1.5 电机就绪后，才允许遥控器更新目标位置 */
          if (AX_SBUS_GetRxData(rc_channels)) {
            Update_Target_Position_From_Remote(rc_channels[0]);
          }

          position_ctrl_set_target(&g_position_ctrl, g_target_position_rad);

          /* 1.6 运行位置控制 (输出速度指令) */
          float cmd_speed = position_ctrl_run(&g_position_ctrl);

          /* 1.7 发送速度指令到电机 */
          motor_ctrl_set_speed(cmd_speed, 2.0f);
        }
      } else {
        g_position_ctrl.output_vel = 0.0f;
      }
    }
    
    /* ==========================================================
     * 2. 电机通信任务 (20ms周期)
     * ========================================================== */
    if (now - last_motor_tick >= 20) {
      last_motor_tick = now;
      motor_ctrl_task();
    }
    
    /* ==========================================================
     * 3. 失控保护检查
     * ========================================================== */
    uint8_t failsafe, frame_lost;
    AX_SBUS_GetFlags(&failsafe, &frame_lost);
    if (failsafe) {
      /* 失控保护: 目标位置设为当前位置，电机停止 */
      g_target_position_rad = motor_position_get_rad(&g_motor_pos_unwrap);
    }
    
    /* ==========================================================
     * 4. 调试输出 (100ms周期, VOFA+格式)
     * ========================================================== */
    if (now - last_print_tick >= 100) {
      last_print_tick = now;
      
      float target_rad = position_ctrl_get_target(&g_position_ctrl);
      float actual_rad = position_ctrl_get_actual(&g_position_ctrl);
      float error_rad = target_rad - actual_rad;
      
      /* 诊断信息：检查电机初始化状态和CAN通信 */
      extern volatile uint8_t g_motor_setup_done;
      extern volatile uint8_t g_motor_rx_seen;
      extern volatile uint8_t g_can_tx_stalled;
      uint16_t diag_sbus_ch0 = 0U;
      int diag_ch0_value = Get_Diag_Sbus_Ch0(&diag_sbus_ch0) ? (int)diag_sbus_ch0 : -1;
      int diag_setup_step = (int)motor_ctrl_get_setup_step(0);
      int diag_run_mode = (int)motor_ctrl_get_run_mode_cache(0);
      
      /* VOFA+ FireWater协议: 目标位置,实际位置,误差,输出速度,初始化状态,收到反馈,CAN卡住\n */
      char buf[180];
      int len = snprintf(buf, sizeof(buf),
                        "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
                        (int)(target_rad * 1000),
                        (int)(actual_rad * 1000),
                        (int)(error_rad * 1000),
                        (int)(g_position_ctrl.output_vel * 1000),
                        (int)g_motor_setup_done,
                        (int)g_motor_rx_seen,
                        (int)g_can_tx_stalled,
                        diag_setup_step,
                        diag_run_mode,
                        diag_ch0_value,
                        (int)g_control_armed,
                        (int)g_has_motor_feedback);
      HAL_UART_Transmit(&huart1, (uint8_t*)buf, len, 50);
    }
    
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
static void Update_Target_Position_From_Remote(uint16_t sbus_ch0)
  {
    float stick = (float)sbus_ch0 - 992.0f;  /* -512 ~ +512 */

    /* 死区检查 */
    if (stick > -POS_CTRL_DEADZONE && stick < POS_CTRL_DEADZONE) {
      return;  /* 中位: 不改变目标位置 */
    }

    /* 计算位置增量 */
    float stick_norm = stick / 500.0f;  /* 归一化到约 ±1.0 */
    float delta = stick_norm * POS_CTRL_SENSITIVITY;  /* 增量 (rad) */

    /* 应用到目标位置 */
    g_target_position_rad += delta;
}

static uint8_t Get_Diag_Sbus_Ch0(uint16_t *sbus_ch0)
  {
    uint8_t raw_buf[25];

    if (sbus_ch0 == NULL) {
      return 0U;
    }

    if (AX_SBUS_GetRawData(raw_buf, sizeof(raw_buf)) < 23U) {
      return 0U;
    }

    *sbus_ch0 = (((uint16_t)raw_buf[1] >> 0) | ((uint16_t)raw_buf[2] << 8)) & 0x07FFU;
    return 1U;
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
