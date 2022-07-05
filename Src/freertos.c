/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * This notice applies to any and all portions of this file
  * that are not between comment pairs USER CODE BEGIN and
  * USER CODE END. Other portions of this file, whether 
  * inserted by the user or by software development tools
  * are owned by their respective copyright owners.
  *
  * Copyright (c) 2018 STMicroelectronics International N.V. 
  * All rights reserved.
  *
  * Redistribution and use in source and binary forms, with or without 
  * modification, are permitted, provided that the following conditions are met:
  *
  * 1. Redistribution of source code must retain the above copyright notice, 
  *    this list of conditions and the following disclaimer.
  * 2. Redistributions in binary form must reproduce the above copyright notice,
  *    this list of conditions and the following disclaimer in the documentation
  *    and/or other materials provided with the distribution.
  * 3. Neither the name of STMicroelectronics nor the names of other 
  *    contributors to this software may be used to endorse or promote products 
  *    derived from this software without specific written permission.
  * 4. This software, including modifications and/or derivative works of this 
  *    software, must execute solely and exclusively on microcontroller or
  *    microprocessor devices manufactured by or for STMicroelectronics.
  * 5. Redistribution and use of this software other than as permitted under 
  *    this license is void and will automatically terminate your rights under 
  *    this license. 
  *
  * THIS SOFTWARE IS PROVIDED BY STMICROELECTRONICS AND CONTRIBUTORS "AS IS" 
  * AND ANY EXPRESS, IMPLIED OR STATUTORY WARRANTIES, INCLUDING, BUT NOT 
  * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A 
  * PARTICULAR PURPOSE AND NON-INFRINGEMENT OF THIRD PARTY INTELLECTUAL PROPERTY
  * RIGHTS ARE DISCLAIMED TO THE FULLEST EXTENT PERMITTED BY LAW. IN NO EVENT 
  * SHALL STMICROELECTRONICS OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
  * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
  * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, 
  * OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF 
  * LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING 
  * NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
  * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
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
#include "sys.h"
#include "led.h"
#include "can.h"
#include "driver_remote.h"
#include "driver_chassis.h"
#include "task_remote.h"
#include "task_chassis.h"
#include "task_lostcounter.h"
#include "task_gimbal.h"
#include "bsp_watchdog.h"
#include "driver_gimbal.h"
#include "task_feedmotor.h"
#include "delay.h"
#include "usbd_cdc_if.h"
#include "driver_vision.h"
#include "interface_base.h"
#include "task_communicate.h"
#include "task_RMD.h"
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
osThreadId judge_unpack_task_t;

/* USER CODE END Variables */
osThreadId LED_TaskHandle;
osThreadId Chassis_TaskHandle;
osThreadId FeedMotor_TaskHandle;
osThreadId Remote_TaskHandle;
osThreadId LostCounter_TaskHandle;
osThreadId Gimbal_TaskHandle;
osThreadId StuInteractive_TaskHandle;
//osThreadId RMD_TaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */


/* USER CODE END FunctionPrototypes */

void LEDTask(void const * argument);
void ChassisTask(void const * argument);
void FeedMotorTask(void const * argument);
void RemoteTask(void const * argument);
void LostCounterTask(void const * argument);
void GimbalTask(void const * argument);
void StuInteractiveTask(void const * argument);
//void RMDTask(void const * argument);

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

  /* Create the thread(s) */
  /* definition and creation of LED_Task */
  osThreadDef(LED_Task, LEDTask, osPriorityLow, 0, 64);
  LED_TaskHandle = osThreadCreate(osThread(LED_Task), NULL);

  /* definition and creation of Chassis_Task */
  osThreadDef(Chassis_Task, ChassisTask, osPriorityAboveNormal, 0, 512);
  Chassis_TaskHandle = osThreadCreate(osThread(Chassis_Task), NULL);

  /* definition and creation of FeedMotor_Task */
  osThreadDef(FeedMotor_Task, FeedMotorTask, osPriorityNormal, 0, 512);
  FeedMotor_TaskHandle = osThreadCreate(osThread(FeedMotor_Task), NULL);

  /* definition and creation of Remote_Task */
  osThreadDef(Remote_Task, RemoteTask, osPriorityRealtime, 0, 256);
  Remote_TaskHandle = osThreadCreate(osThread(Remote_Task), NULL);

  /* definition and creation of LostCounter_Task */
  osThreadDef(LostCounter_Task, LostCounterTask, osPriorityLow, 0, 64);
  LostCounter_TaskHandle = osThreadCreate(osThread(LostCounter_Task), NULL);

  /* definition and creation of Gimbal_Task */
  osThreadDef(Gimbal_Task, GimbalTask, osPriorityHigh, 0, 512);
  Gimbal_TaskHandle = osThreadCreate(osThread(Gimbal_Task), NULL);

  /* definition and creation of StuInteractive_Task */
  osThreadDef(StuInteractive_Task, StuInteractiveTask, osPriorityLow, 0, 512);
  StuInteractive_TaskHandle = osThreadCreate(osThread(StuInteractive_Task), NULL);

  /* definition and creation of RMD_Task */
//  osThreadDef(RMD_Task, RMDTask, osPriorityHigh, 0, 512);
//  RMD_TaskHandle = osThreadCreate(osThread(RMD_Task), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
	osThreadDef(unpackTask, judge_unpack_task, osPriorityNormal, 0, 512);
	judge_unpack_task_t = osThreadCreate(osThread(unpackTask), NULL);
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */
}

/* USER CODE BEGIN Header_LEDTask */
/**
  * @brief  Function implementing the LED_Task thread.
  * @param  argument: Not used 
  * @retval None
  */

//unsigned char	send_buffer[]="Hello World!";




extern u8 init_Wifi_flag;
SemaphoreHandle_t xSemaphore;//wifi的二值信号
extern u8 Remote_Lost_Flag;

/* USER CODE END Header_LEDTask */
void LEDTask(void const * argument)
{

  /* USER CODE BEGIN LEDTask */
  /* Infinite loop */
	
	
	
  for(;;)
  {
		LED0=!LED0;
    osDelay(500);
  }
  /* USER CODE END LEDTask */
}

/* USER CODE BEGIN Header_ChassisTask */
/**
* @brief Function implementing the Chassis_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ChassisTask */
void ChassisTask(void const * argument)
{
  /* USER CODE BEGIN ChassisTask */
//	while(GetLostCounterData()[CHASSIS_MOTOR_0]>CHASSIS_LOST_TOLERANCE_MS)
//	{
//		osDelay(1);
//	}

//	while(GetLostCounterData()[CHASSIS_MOTOR_1]>CHASSIS_LOST_TOLERANCE_MS)
//	{
//		osDelay(1);
//	}

//	while(GetLostCounterData()[CHASSIS_MOTOR_2]>CHASSIS_LOST_TOLERANCE_MS)
//	{
//		osDelay(1);
//	}

//	while(GetLostCounterData()[CHASSIS_MOTOR_3]>CHASSIS_LOST_TOLERANCE_MS)
//	{
//		osDelay(1);
//	}
  /* Infinite loop */
  for(;;)
  {
		ChassisControlTask();
    osDelay(1);
  }
  /* USER CODE END ChassisTask */
}

/* USER CODE BEGIN Header_FeedMotorTask */
/**
* @brief Function implementing the FeedMotor_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_FeedMotorTask */
void FeedMotorTask(void const * argument)
{
  /* USER CODE BEGIN FeedMotorTask */
  /* Infinite loop */
  for(;;)
  {
		FeedMotorControlLogic();
		osDelay(1);
  }
  /* USER CODE END FeedMotorTask */
}

/* USER CODE BEGIN Header_RemoteTask */
/**
* @brief Function implementing the Remote_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_RemoteTask */
void RemoteTask(void const * argument)
{
  /* USER CODE BEGIN RemoteTask */
	osEvent event;
	RemoteInit();
  /* Infinite loop */
  for(;;)
  {
		event = osSignalWait(REMOTE_UART_RX_SIGNAL,osWaitForever);
		if(event.status==osEventSignal)									
		{
			if(event.value.signals & REMOTE_UART_RX_SIGNAL)//收到遥控器信号量
			{
         if(!RemoteTaskControl())
			 {
				 LostCounterFeed(REMOTE_LOST_COUNT);
				 Remote_Lost_Flag = 0 ; 
			 }
			}
		}
  }
  /* USER CODE END RemoteTask */
}

/* USER CODE BEGIN Header_LostCounterTask */
/**
* @brief Function implementing the LostCounter_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_LostCounterTask */
u8 FeedDogFlag=1;
void LostCounterTask(void const * argument)
{
  /* USER CODE BEGIN LostCounterTask */
  /* Infinite loop */
  for(;;)
  {
		LostCounterControl(LostCounterCount());
		if (FeedDogFlag)
	    FeedIndependentWatchDog();
    osDelay(50);
  }
  /* USER CODE END LostCounterTask */
}

/* USER CODE BEGIN Header_GimbalTask */
/**
* @brief Function implementing the Gimbal_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_GimbalTask */
volatile uint32_t time_cnt = 0;
void GimbalTask(void const * argument)
{
  /* USER CODE BEGIN GimbalTask */
	GimbalInit();
	VisionInit();
//	while(GetLostCounterData()[GIMBAL_MOTOR_PITCH]>GIMBAL_LOST_TOLERANCE_MS)
//	{
//		vTaskDelay(1);								//精准控制时间离散节奏
//	}

//	while(GetLostCounterData()[GIMBAL_MOTOR_YAW]>GIMBAL_LOST_TOLERANCE_MS)
//	{
//		vTaskDelay(1);								//精准控制时间离散节奏
//	}
  /* Infinite loop */
  for(;;)
  {
		GimbalControlTask();
		time_cnt++;
    osDelay(1);
  }
  /* USER CODE END GimbalTask */
}

/* USER CODE BEGIN Header_StuInteractiveTask */
/**
* @brief Function implementing the StuInteractiveTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StuInteractiveTask */
void StuInteractiveTask(void const * argument)
{
  /* USER CODE BEGIN StuInteractiveTask */
  /* Infinite loop */
  for(;;)
  {
		StuInteractiveData();
    osDelay(125);
  }
  /* USER CODE END StuInteractiveTask */
}

/* USER CODE BEGIN Header_RMDTask */
/**
* @brief Function implementing the RMD_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_RMDTask */
//void RMDTask(void const * argument)
//{
//  /* USER CODE BEGIN RMDTask */
//  /* Infinite loop */
//  for(;;)
//  {
//    osDelay(5);
//  }
//  /* USER CODE END RMDTask */
//}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void DMAUsart1DataFinishedHandle(void)
{
	osSignalSet(Remote_TaskHandle,REMOTE_UART_RX_SIGNAL);
}





/* USER CODE END Application */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
