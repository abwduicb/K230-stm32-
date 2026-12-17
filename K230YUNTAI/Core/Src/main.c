/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  */
 /* USER CODE END Header */

#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include "OLED.h"
#include <stdlib.h>
/* USER CODE END Includes */

/* USER CODE BEGIN PV */

uint8_t rx_byte;
char coord_str[7];
uint8_t idx = 0;

/* 图像中心 */
#define IMG_CENTER_X 160
#define IMG_CENTER_Y 120

/* 舵机 PWM 范围 */
#define SERVO_MIN 50
#define SERVO_MAX 200

/* PWM 步长（最小 4） */
#define SERVO_STEP 2

/* 死区 */
#define DEAD_ZONE 40

int servo_x_pwm = 150;
int servo_y_pwm = 150;

/* ===== PID 参数 ===== */
float Kp = 0.006f;
float Ki = 0;
float Kd = 0.04f;

/* X 轴 PID */
float err_x = 0, err_x_last = 0, err_x_sum = 0;
/* Y 轴 PID */
float err_y = 0, err_y_last = 0, err_y_sum = 0;

/* USER CODE END PV */

/* Private function prototypes */
void SystemClock_Config(void);

/* USER CODE BEGIN PFP */
int Servo_Limit(int pwm);
int PID_Calc(float err, float *err_sum, float *err_last);
/* USER CODE END PFP */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();

  OLED_Init();
  OLED_Clear();
  OLED_ShowString(1, 1, "PID READY");

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);

  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, servo_x_pwm);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, servo_y_pwm);

  while (1)
  {
    if (HAL_UART_Receive(&huart1, &rx_byte, 1, HAL_MAX_DELAY) == HAL_OK)
    {
      if (rx_byte >= '0' && rx_byte <= '9')
      {
        if (idx < 6) coord_str[idx++] = rx_byte;
      }
      else if (rx_byte == '\n')
      {
        if (idx == 6)
        {
          coord_str[6] = '\0';

          int target_x =
              (coord_str[0]-'0')*100 +
              (coord_str[1]-'0')*10 +
              (coord_str[2]-'0');

          int target_y =
              (coord_str[3]-'0')*100 +
              (coord_str[4]-'0')*10 +
              (coord_str[5]-'0');

          /* ===== 计算误差 ===== */
          err_x = IMG_CENTER_X - target_x;
          err_y = IMG_CENTER_Y - target_y;

          /* ===== 死区处理 ===== */
          if (abs(err_x) < DEAD_ZONE) err_x = 0;
          if (abs(err_y) < DEAD_ZONE) err_y = 0;

          /* ===== PID 输出 ===== */
          int step_x = PID_Calc(err_x, &err_x_sum, &err_x_last);
          int step_y = PID_Calc(err_y, &err_y_sum, &err_y_last);

          servo_x_pwm += step_x;
          servo_y_pwm += step_y;

          servo_x_pwm = Servo_Limit(servo_x_pwm);
          servo_y_pwm = Servo_Limit(servo_y_pwm);

          __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, servo_x_pwm);
          __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, servo_y_pwm);

          /* ===== OLED 显示 ===== */
          OLED_Clear();

          OLED_ShowString(1, 1, "RX:");
          OLED_ShowString(1, 4, coord_str);

          OLED_ShowString(2, 1, "X:");
          OLED_ShowNum(2, 3, servo_x_pwm, 4);

          OLED_ShowString(3, 1, "Y:");
          OLED_ShowNum(3, 3, servo_y_pwm, 4);
        }
        idx = 0;
      }
    }
  }
}

/* ===== PID 计算（输出步进） ===== */
int PID_Calc(float err, float *err_sum, float *err_last)
{
  *err_sum += err;

  /* 防积分爆炸 */
  if (*err_sum > 3000) *err_sum = 3000;
  if (*err_sum < -3000) *err_sum = -3000;

  float out = Kp * err
            + Ki * (*err_sum)
            + Kd * (err - *err_last);

  *err_last = err;

  if (out > 0)  return  SERVO_STEP;
  if (out < 0)  return -SERVO_STEP;
  return 0;
}

/* PWM 限幅 */
int Servo_Limit(int pwm)
{
  if (pwm < SERVO_MIN) return SERVO_MIN;
  if (pwm > SERVO_MAX) return SERVO_MAX;
  return pwm;
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  HAL_RCC_OscConfig(&RCC_OscInitStruct);

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK |
                               RCC_CLOCKTYPE_SYSCLK |
                               RCC_CLOCKTYPE_PCLK1 |
                               RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}