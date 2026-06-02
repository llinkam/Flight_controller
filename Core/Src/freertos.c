/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "PWM_Motor.h"
#include "NRF24L01.h"
#include "PWM_LED.h"
#include "usart.h"
#include "Com_config.h"
#include "MPU6050.h"
#include <stdio.h>

#include "Mahony.h"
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
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for Flight_PWM */
osThreadId_t Flight_PWMHandle;
const osThreadAttr_t Flight_PWM_attributes = {
  .name = "Flight_PWM",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for NRF_RXData */
osThreadId_t NRF_RXDataHandle;
const osThreadAttr_t NRF_RXData_attributes = {
  .name = "NRF_RXData",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for MPU6050 */
osThreadId_t MPU6050Handle;
const osThreadAttr_t MPU6050_attributes = {
  .name = "MPU6050",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartFlight_PWMTask(void *argument);
void StartNRF_RXData(void *argument);
void StartMPU6050(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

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
  /* creation of Flight_PWM */
  Flight_PWMHandle = osThreadNew(StartFlight_PWMTask, NULL, &Flight_PWM_attributes);

  /* creation of NRF_RXData */
  NRF_RXDataHandle = osThreadNew(StartNRF_RXData, NULL, &NRF_RXData_attributes);

  /* creation of MPU6050 */
  MPU6050Handle = osThreadNew(StartMPU6050, NULL, &MPU6050_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

uint16_t XX = 0;  // 油门PWM值，由NRF接收任务更新

/* USER CODE BEGIN Header_StartFlight_PWMTask */
/**
  * @brief  Function implementing the Flight_PWM thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartFlight_PWMTask */
void StartFlight_PWMTask(void *argument)
{
  /* USER CODE BEGIN StartFlight_PWMTask */
  Motor_Init();
  /* Infinite loop */
  for(;;)
  {
      // Motor_SetPWM(&Motor_RR, 100);
      // Motor_SetPWM(&Motor_LF, 100);
      // Motor_SetPWM(&Motor_LR, 100);
      // Motor_SetPWM(&Motor_RF, 100);
    osDelay(10);
  }
  /* USER CODE END StartFlight_PWMTask */
}

/* USER CODE BEGIN Header_StartNRF_RXData */
/**
* @brief Function implementing the NRF_RXData thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartNRF_RXData */
void StartNRF_RXData(void *argument)
{
  extern NRF24L01 NRF;
  extern uint8_t RX_Buf[];
  NRF24L01_RX_Mode(&NRF);
  for(;;)
  {
    uint8_t status = 0;
    NRF24L01_Read_RegState(&NRF, &status);
    if(status & NRF_STATUS_RX_DR)
    {
      NRF24L01_R_RX_PAYLOAD(&NRF, RX_Buf, NRF_REMOTE_PAYLOAD_SIZE, 100);
      Joystick_ADC *joy = (Joystick_ADC *)RX_Buf;
      if(joy->thr < 0) joy->thr = 0;
      if(joy->thr > 1000) joy->thr = 1000;
      XX = (uint16_t)joy->thr;
      uint8_t clr = NRF_STATUS_RX_DR;
      NRF24L01_W_Cmd(&NRF, REG_STATUS, &clr, 1, 100);
    }
    osDelay(1);
  }
}
  /* USER CODE END StartNRF_RXData */


/* USER CODE BEGIN Header_StartMPU6050 */
/**
* @brief Function implementing the MPU6050 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMPU6050 */
void StartMPU6050(void *argument)
{
  /* USER CODE BEGIN StartMPU6050 */
  extern MPU6050_Handle handle;
  extern MPU6050_Data_TypeDef MPU6050_Data;
  extern Average_Data_TypeDef average_data;
  extern Euler_TypeDef Euler;
  /* Infinite loop */
  for(;;)
  {
    MPU6050_GetData(&handle, &MPU6050_Data, &average_data);
    Mahony_DealData(&MPU6050_Data);
    Mahony_GetEuler(&Euler);
    //printf(":R:%.1f P:%.1f Y:%.1f\r\n", Euler.roll, Euler.pitch, Euler.yaw);
    osDelay(1);
  }
  /* USER CODE END StartMPU6050 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

