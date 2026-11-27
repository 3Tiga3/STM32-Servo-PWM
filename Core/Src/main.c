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
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>        // snprintf 要用
#include "string.h"       // strlen 要用
#include "OLED.h"         // 屏幕：OLED_Init / OLED_Clear / OLED_ShowString / OLED_ShowNum
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* 舵机的全部状态，一个结构体装下 */
typedef struct
{
  uint8_t  angle;       // 目标角度（对外显示的值，0~180）
  uint16_t ccr;         // 写进 TIM2->CCR1 的值（已按 2~178 限幅换算）
  uint32_t tick_base;   // 上一次换角度的时间戳，用来判"过没到 1 秒"
} ServoState_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SERVO_STEP_MS     1000U   // 必做项：每个点停 1 秒
#define SERVO_ANGLE_MIN   2U      // 两端各留 2° 余量，别顶到机械限位
#define SERVO_ANGLE_MAX   178U
#define KEY_DEBOUNCE_MS   20U     // 按键消抖窗口
#define KEY_NONE          0U
#define KEY_UP            1U      // PA11：+15°
#define KEY_DOWN          2U      // PB0 ：-15°
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static ServoState_t g_servo = { 0U, 0U, 0U };   // 上电先放 0°

/* 必做项要求的五个点，按顺序走 */
static const uint8_t s_angle_table[5] = { 0U, 45U, 90U, 135U, 180U };
static uint8_t  s_pos   = 0U;    // 现在停在表里第几个点
static uint8_t  s_auto  = 1U;    // 1=自动按表扫描  0=按过键，交给手动

/* 按键轮询用：存上一次电平 + 上一次受理时间 */
static uint8_t  s_key_prev_pa11 = 1U;
static uint8_t  s_key_prev_pb0  = 1U;
static uint32_t s_key_last_tick = 0U;

static char     tx_buf[64];              // ⚠️ 必须 static：Transmit_IT 是异步的，局部变量函数一返回就没了
static volatile uint8_t report_dirty = 0U;   // 1=串口该发一包
static volatile uint8_t ui_dirty     = 0U;   // 1=屏幕该刷一次
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static uint16_t Angle_To_Ccr(uint8_t angle);
static void     Servo_Apply(void);
static void     Servo_SetAngle(uint8_t angle);
static void     Servo_Process(void);
static void     Key_Process(void);
static void     Report_Request(void);
static void     Report_Process(void);
static void     Ui_Process(void);
static void     Ui_Refresh(void);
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
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);   // ⚠️ 不开这句，PA0 上永远没有波形

  s_pos   = 0U;
  s_auto  = 1U;
  Servo_SetAngle(s_angle_table[s_pos]);       // 先把 0° 摆好
  g_servo.tick_base = HAL_GetTick();          // 1 秒的起点从"现在"算
  report_dirty = 1U;                          // 上电先报一次，串口助手一打开就能看到值

  OLED_Init();                                // 内部会调 OLED_I2C_Init，配 PB8/PB9
  OLED_Clear();                               // 上电清一次全屏
  ui_dirty = 1U;                              // 立刻画四行
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Key_Process();      // 读两个按键，按了就把角度 ±15° 并切成手动
    Servo_Process();    // 自动模式下每 1 秒走到下一个点
    Report_Process();   // 有脏标记才真正发串口
    Ui_Process();       // 有脏标记才真正刷屏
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

/* USER CODE BEGIN 4 */
/* ----------------------------------------------------------------------------
 * 1) 角度 → CCR
 *    PSC=71、ARR=19999 ⇒ 计数频率 = 72MHz/72 = 1MHz，1 个数 = 1µs，
 *    一个周期 20000 个数 = 20ms = 50Hz，正好是舵机要的。
 *    所以 CCR 的数字 = 高电平的微秒数，不用再乘除。
 * -------------------------------------------------------------------------- */
static uint16_t Angle_To_Ccr(uint8_t angle)
{
  uint32_t a = angle;

  if (a < SERVO_ANGLE_MIN) a = SERVO_ANGLE_MIN;   // 两端各留 2° 余量
  if (a > SERVO_ANGLE_MAX) a = SERVO_ANGLE_MAX;

  return (uint16_t)(500U + a * 2000U / 180U);     // 0°=500µs，180°=2500µs，线性插值
}

/* 把 ccr 真正写进比较寄存器 —— 这一步之后波形才变 */
static void Servo_Apply(void)
{
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, g_servo.ccr);
}

/* 改角度：换算 → 写寄存器 → 通知串口和屏幕 */
static void Servo_SetAngle(uint8_t angle)
{
  if (angle > 180U) angle = 180U;

  g_servo.angle = angle;
  g_servo.ccr   = Angle_To_Ccr(angle);
  Servo_Apply();
  Report_Request();
}

/* ----------------------------------------------------------------------------
 * 2) 自动扫描：每 1 秒走到表里的下一个点
 *    判时长的写法必须是 (now - base)，不是 now > base + 1000，
 *    否则 HAL_GetTick 溢出（约 49.7 天）那一刻会卡死。
 * -------------------------------------------------------------------------- */
static void Servo_Process(void)
{
  uint32_t now;

  if (s_auto == 0U) return;                        // 按过键就交给手动，不再自动走

  now = HAL_GetTick();
  if ((uint32_t)(now - g_servo.tick_base) < SERVO_STEP_MS) return;   // 1 秒没到

  g_servo.tick_base += SERVO_STEP_MS;              // 累加而不是 = now，避免每次晚几 ms 累积成漂移
  s_pos = (uint8_t)((s_pos + 1U) % 5U);
  Servo_SetAngle(s_angle_table[s_pos]);
}

/* ----------------------------------------------------------------------------
 * 3) 按键：轮询两个脚，检测"松→按"的下降沿，20ms 内不重复受理
 *    PA11 和 PB0 都配成内部上拉 + 按下接 GND，所以"按"= 读到 0。
 *    为什么用轮询不用中断：PB0 的 EXTI0 在 CubeMX 里没开 NVIC，
 *    用中断就得重配工程并重新生成代码；轮询在这里完全够用，也更好讲。
 * -------------------------------------------------------------------------- */
static void Key_Process(void)
{
  uint8_t  pa11 = (uint8_t)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_11);
  uint8_t  pb0  = (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0);
  uint8_t  hit  = KEY_NONE;
  uint32_t now  = HAL_GetTick();

  /* 从"上次是高、这次是低"才算一次按下 —— 按住不放不会连发 */
  if (pa11 == 0U && s_key_prev_pa11 == 1U) hit = KEY_UP;
  if (pb0  == 0U && s_key_prev_pb0  == 1U) hit = KEY_DOWN;

  s_key_prev_pa11 = pa11;
  s_key_prev_pb0  = pb0;

  if (hit == KEY_NONE) return;
  if ((uint32_t)(now - s_key_last_tick) < KEY_DEBOUNCE_MS) return;   // 消抖
  s_key_last_tick = now;

  s_auto = 0U;                                     // 一按键就退出自动扫描

  if (hit == KEY_UP)
  {
    if (g_servo.angle <= 165U) Servo_SetAngle((uint8_t)(g_servo.angle + 15U));
    else                       Servo_SetAngle(180U);          // 顶到头就停在 180
  }
  else
  {
    if (g_servo.angle >= 15U)  Servo_SetAngle((uint8_t)(g_servo.angle - 15U));
    else                       Servo_SetAngle(0U);            // 到底就停在 0
  }
}

/* 谁改了状态，末尾调一下这个 —— 只举旗，不动硬件 */
static void Report_Request(void)
{
  report_dirty = 1U;
  ui_dirty     = 1U;
}

/* ----------------------------------------------------------------------------
 * 4) 串口上报：ANGLE / CCR / PULSE 三个值
 *    两个必须注意的地方：
 *    ① tx_buf 必须是 static/全局（Transmit_IT 是异步的，局部变量函数返回就没了）
 *    ② 发之前查 gState，上一包还没发完就这圈先不发，下圈再来
 * -------------------------------------------------------------------------- */
static void Report_Process(void)
{
  int len;

  if (report_dirty == 0U) return;
  if (huart2.gState != HAL_UART_STATE_READY) return;   // 忙 → 下圈再说，不能硬发

  len = snprintf(tx_buf, sizeof(tx_buf), "ANGLE=%d,CCR=%d,PULSE=%dus\r\n",
                 (int)g_servo.angle, (int)g_servo.ccr, (int)g_servo.ccr);
  if (len <= 0 || (size_t)len >= sizeof(tx_buf)) return;   // 打包失败就不发

  report_dirty = 0U;                                   // 先清旗，再启动发送
  HAL_UART_Transmit_IT(&huart2, (uint8_t *)tx_buf, (uint16_t)len);
}

/* 5) 屏幕：只在状态变了才刷，不清屏，所以不闪 */
static void Ui_Process(void)
{
  if (ui_dirty == 0U) return;
  ui_dirty = 0U;
  Ui_Refresh();
}

static void Ui_Refresh(void)
{
  OLED_ShowString(1, 1, "ANGLE: ");
  OLED_ShowNum(1, 8, g_servo.angle, 3);            // 补零成 3 位，对齐好看

  OLED_ShowString(2, 1, "CCR:   ");
  OLED_ShowNum(2, 8, g_servo.ccr, 4);              // 500 ~ 2478，4 位刚好

  OLED_ShowString(3, 1, "PULSE: ");
  OLED_ShowNum(3, 8, g_servo.ccr, 4);              // 1 个数 = 1µs，所以脉宽数值就等于 CCR
  OLED_ShowString(3, 12, "us ");

  OLED_ShowString(4, 1, "MODE:  ");
  OLED_ShowString(4, 8, (s_auto != 0U) ? "AUTO" : "MANU");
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
     ex: printf("Wrong parameter value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
