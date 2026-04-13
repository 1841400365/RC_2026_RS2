/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 浣嶇疆闂幆鎺у埗涓荤▼搴?- 浣跨敤瀹屾暣PID+瑙ｅ嵎缁曠畻娉?
  *
  * 鎺у埗閫昏緫:
  * 1. 浣跨敤 motor_position 妯″潡澶勭悊缂栫爜鍣ㄨВ鍗风粫锛堝鍦堢疮璁★級
  * 2. 浣跨敤 position_ctrl 妯″潡杩涜浣嶇疆鐜疨ID鎺у埗
  * 3. 閬ユ帶鍣–H0: 澧為噺寮忔帶鍒剁洰鏍囦綅缃?
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "dma.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ax_sbus_c.h"
#include "motor_ctrl.h"
#include "motor_position.h"    /* 瑙ｅ嵎缁曠畻娉?*/
#include "position_ctrl.h"     /* 浣嶇疆鐜疨ID */
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define POS_CTRL_DEADZONE       120     /* 鎽囨潌姝诲尯锛氫腑浣嵚?20鑼冨洿鍐呬笉鍝嶅簲 */
#define POS_CTRL_SENSITIVITY    0.02f   /* 浣嶇疆澧為噺鐏垫晱搴︼細瓒婂皬瓒婃參锛屾帹婊?绉掔害杞?鍦?*/
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* 浣嶇疆鎺у埗鍣ㄥ疄渚?*/
PositionController_t g_position_ctrl;

/* 瑙ｅ嵎缁曞疄渚?*/
MotorPosition_Unwrap g_motor_pos_unwrap;

/* 鐩爣浣嶇疆锛堝鍦堢疮璁″€硷級 */
float g_target_position_rad = 0.0f;

/* 鎺у埗鍑嗗叆鐘舵€?*/
uint8_t g_has_motor_feedback = 0U;   /* 鏄惁宸茬粡鎷垮埌杩囩數鏈哄弽棣?*/
uint8_t g_control_armed = 0U;        /* 鏄惁鍏佽杩涘叆浣嶇疆闂幆鎺у埗 */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Update_Target_Position_From_Remote(uint16_t sbus_ch0);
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

  /* 瀹氭椂鍣?*/
  uint32_t last_control_tick = 0;   /* 浣嶇疆鎺у埗鍛ㄦ湡 (1ms) */
  uint32_t last_motor_tick = 0;     /* 鐢垫満閫氫俊鍛ㄦ湡 (20ms) */
  uint32_t last_print_tick = 0;     /* 璋冭瘯鎵撳嵃鍛ㄦ湡 (100ms) */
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
  MX_USART1_UART_Init();
  MX_I2C3_Init();
  MX_SPI1_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  /* 鍒濆鍖栦覆鍙ｈ皟璇?*/
  HAL_UART_Transmit(&huart1, (uint8_t*)"\n=== 浣嶇疆闂幆+瑙ｅ嵎缁曟帶鍒?===\n", 35, 100);

  /* 鍚姩SBUS鎺ユ敹 */
  AX_SBUS_EnableRxIT();
  HAL_UART_Transmit(&huart1, (uint8_t*)"SBUS Ready\n", 11, 100);

  /* 鍒濆鍖栬В鍗风粫绠楁硶 */
  motor_position_init(&g_motor_pos_unwrap);
  HAL_UART_Transmit(&huart1, (uint8_t*)"Motor Position Init OK\n", 23, 100);

  /* 鍒濆鍖栦綅缃帶鍒跺櫒 (PID) */
  position_ctrl_init(&g_position_ctrl);
  /* 璁剧疆PID鍙傛暟: Kp=3.0, Ki=0.0, Kd=0.2, 绉垎涓婇檺=5.0, 杈撳嚭涓婇檺=5.0 */
  position_ctrl_set_pid(&g_position_ctrl, 4.0f, 0.3f, 0.0f, 5.0f, 5.0f);
  HAL_UART_Transmit(&huart1, (uint8_t*)"Position Ctrl Init OK\n", 22, 100);

  /* 鍒濆鍖栫數鏈烘帶鍒?*/
  motor_ctrl_init();
  HAL_UART_Transmit(&huart1, (uint8_t*)"Motor Init OK\n", 14, 100);

  HAL_UART_Transmit(&huart1, (uint8_t*)"System Ready!\n\n", 15, 100);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();

    /* ==========================================================
     * 1. 浣嶇疆鎺у埗寰幆 (1ms鍛ㄦ湡)
     * ========================================================== */
    if (now - last_control_tick >= 1) {
      last_control_tick = now;

      /* 1.1 鍙湁纭鏀跺埌鐢垫満鍙嶉鍚庯紝鎵嶆洿鏂颁富寰幆鍐呯殑瑙ｅ嵎缁曠姸鎬?*/
      if (motor_ctrl_is_comm_ok(0)) {
        uint16_t raw_encoder = motor_ctrl_get_raw_encoder(0);  /* 鑾峰彇鐢垫満0鐨勭紪鐮佸櫒鍊?*/

        if (g_has_motor_feedback == 0U) {
          motor_position_reset(&g_motor_pos_unwrap);
          g_has_motor_feedback = 1U;
        }

        motor_position_update(&g_motor_pos_unwrap, raw_encoder);

        /* 1.2 鑾峰彇瑙ｅ嵎缁曞悗鐨勪綅缃紙寮у害锛?*/
        float actual_position = motor_position_get_rad(&g_motor_pos_unwrap);

        /* 1.3 濮嬬粓鍏堟洿鏂板弽棣堬紝璁╄皟璇曡緭鍑虹湅鍒板綋鍓嶄綅缃?*/
        position_ctrl_update_feedback(&g_position_ctrl, actual_position);

        /* 1.4 鐢垫満鏈氨缁墠锛屼笉鍏佽閬ユ帶鍣ㄩ┍鍔ㄩ棴鐜?*/
        if (g_control_armed == 0U) {
          g_target_position_rad = actual_position;
          position_ctrl_set_target(&g_position_ctrl, g_target_position_rad);
          g_position_ctrl.output_vel = 0.0f;

          if (motor_ctrl_is_motor_ready(0)) {
            g_control_armed = 1U;
          }
        } else {
          /* 1.5 鐢垫満灏辩华鍚庯紝鎵嶅厑璁搁仴鎺у櫒鏇存柊鐩爣浣嶇疆 */
          if (AX_SBUS_GetRxData(rc_channels)) {
            Update_Target_Position_From_Remote(rc_channels[0]);
          }

          position_ctrl_set_target(&g_position_ctrl, g_target_position_rad);

          /* 1.6 杩愯浣嶇疆鎺у埗 (杈撳嚭閫熷害鎸囦护) */
          float cmd_speed = position_ctrl_run(&g_position_ctrl);

          /* 1.7 鍙戦€侀€熷害鎸囦护鍒扮數鏈?*/
          motor_ctrl_set_speed(cmd_speed, 2.0f);
        }
      } else {
        g_position_ctrl.output_vel = 0.0f;
      }
    }

    /* ==========================================================
     * 2. 鐢垫満閫氫俊浠诲姟 (20ms鍛ㄦ湡)
     * ========================================================== */
    if (now - last_motor_tick >= 20) {
      last_motor_tick = now;
      motor_ctrl_task();
    }

    /* ==========================================================
     * 3. 澶辨帶淇濇姢妫€鏌?
     * ========================================================== */
    uint8_t failsafe, frame_lost;
    AX_SBUS_GetFlags(&failsafe, &frame_lost);
    if (failsafe) {
      /* 澶辨帶淇濇姢: 鐩爣浣嶇疆璁句负褰撳墠浣嶇疆锛岀數鏈哄仠姝?*/
      g_target_position_rad = motor_position_get_rad(&g_motor_pos_unwrap);
    }

    /* ==========================================================
     * 4. 璋冭瘯杈撳嚭 (100ms鍛ㄦ湡, VOFA+鏍煎紡)
     * ========================================================== */
    if (now - last_print_tick >= 100) {
      last_print_tick = now;

      float target_rad = position_ctrl_get_target(&g_position_ctrl);
      float actual_rad = position_ctrl_get_actual(&g_position_ctrl);
      float error_rad = target_rad - actual_rad;

      /* 璇婃柇淇℃伅锛氭鏌ョ數鏈哄垵濮嬪寲鐘舵€佸拰CAN閫氫俊 */
      extern volatile uint8_t g_motor_setup_done;
      extern volatile uint8_t g_motor_rx_seen;
      extern volatile uint8_t g_can_tx_stalled;

      /* VOFA+ FireWater鍗忚: 鐩爣浣嶇疆,瀹為檯浣嶇疆,璇樊,杈撳嚭閫熷害,鍒濆鍖栫姸鎬?鏀跺埌鍙嶉,CAN鍗′綇,鍘熷缂栫爜鍣ㄥ€糪n */
      char buf[120];
      uint16_t raw_encoder = motor_ctrl_get_raw_encoder(0);
      int32_t raw_signed = (int32_t)raw_encoder - 32768;
      int len = snprintf(buf, sizeof(buf),
                        "%d,%d,%d,%d,%d,%d,%d,%ld\n",
                        (int)(target_rad * 1000),
                        (int)(actual_rad * 1000),
                        (int)(error_rad * 1000),
                        (int)(g_position_ctrl.output_vel * 1000),
                        (int)g_motor_setup_done,
                        (int)g_motor_rx_seen,
                        (int)g_can_tx_stalled,
                        (long)raw_signed);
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

  /* 姝诲尯妫€鏌?*/
  if (stick > -POS_CTRL_DEADZONE && stick < POS_CTRL_DEADZONE) {
    return;  /* 涓綅: 涓嶆敼鍙樼洰鏍囦綅缃?*/
  }

  /* 璁＄畻浣嶇疆澧為噺 */
  float stick_norm = stick / 500.0f;  /* 褰掍竴鍖栧埌绾?卤1.0 */
  float delta = stick_norm * POS_CTRL_SENSITIVITY;  /* 澧為噺 (rad) */

  /* 搴旂敤鍒扮洰鏍囦綅缃?*/
  g_target_position_rad += delta;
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
