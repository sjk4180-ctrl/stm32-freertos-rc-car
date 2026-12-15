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
#include "ap/message.h"
#include "ap/task/dist_sensor_task/dist_sensor_task.h"
#include "ap/task/direction_control/direction_control.h"
#include "ap/task/motor_control_task/motor_control_task.h"
#include "ap/task/button_task/button_task.h"
#include "ap/task/lcd_task/lcd_task.h"
#include "ap/task/comm_task/comm_task.h"
#include "ap/task/manual_task/manual_task.h"
#include "driver/lcd/lcd.h"
#include "i2c.h"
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
osThreadId LcdTaskHandle;

/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId MotorTaskHandle;
osThreadId ButtonTaskHandle;
osThreadId CommTaskHandle;
osThreadId DirectionTaskHandle;
osThreadId DistanceTaskHandle;
osMessageQId btnQueHandle;
osMessageQId commQueueHandle;
osMessageQId distQueHandle;
osMessageQId directionQueueHandle;
osMutexId lcdMutexHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void StartLcdTask(void const * argument);

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void StartMotorTask(void const * argument);
void StartButtonTask(void const * argument);
void StartCommTask(void const * argument);
void StartTask05(void const * argument);
void StartTask06(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* definition and creation of lcdMutex */
  osMutexDef(lcdMutex);
  lcdMutexHandle = osMutexCreate(osMutex(lcdMutex));

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* definition and creation of btnQue */
  osMessageQDef(btnQue, 16, uint32_t);
  btnQueHandle = osMessageCreate(osMessageQ(btnQue), NULL);

  /* definition and creation of commQueue */
  osMessageQDef(commQueue, 16, uint32_t);
  commQueueHandle = osMessageCreate(osMessageQ(commQueue), NULL);

  /* definition and creation of distQue */
  osMessageQDef(distQue, 16, distance_data);
  distQueHandle = osMessageCreate(osMessageQ(distQue), NULL);

  /* definition and creation of directionQueue */
  osMessageQDef(directionQueue, 16, uint32_t);
  directionQueueHandle = osMessageCreate(osMessageQ(directionQueue), NULL);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* directionQueue는 xQueueOverwrite로 쓰므로 길이가 반드시 1이어야 한다.
     CubeMX 설정(16)과 상관없이 여기서 길이 1짜리로 다시 만든다. */
  vQueueDelete(directionQueueHandle);
  directionQueueHandle = xQueueCreate(1, sizeof(uint32_t));
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of MotorTask */
  osThreadDef(MotorTask, StartMotorTask, osPriorityNormal, 0, 128);
  MotorTaskHandle = osThreadCreate(osThread(MotorTask), NULL);

  /* definition and creation of ButtonTask */
  osThreadDef(ButtonTask, StartButtonTask, osPriorityNormal, 0, 128);
  ButtonTaskHandle = osThreadCreate(osThread(ButtonTask), NULL);

  /* definition and creation of CommTask */
  osThreadDef(CommTask, StartCommTask, osPriorityNormal, 0, 128);
  CommTaskHandle = osThreadCreate(osThread(CommTask), NULL);

  /* definition and creation of DirectionTask */
  osThreadDef(DirectionTask, StartTask05, osPriorityNormal, 0, 128);
  DirectionTaskHandle = osThreadCreate(osThread(DirectionTask), NULL);

  /* definition and creation of DistanceTask */
  osThreadDef(DistanceTask, StartTask06, osPriorityNormal, 0, 128);
  DistanceTaskHandle = osThreadCreate(osThread(DistanceTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* LcdTask: 다른 태스크보다 우선순위를 낮게 해서 모터/센서 제어를 방해하지 않게 함 */
  osThreadDef(LcdTask, StartLcdTask, osPriorityLow, 0, 256);
  LcdTaskHandle = osThreadCreate(osThread(LcdTask), NULL);
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* defaultTask = ManualTask: 버튼/통신 명령 처리 + 자율/수동 모드 전환 + 수동 모드 모터 명령 */
  manual_task_init();
  /* Infinite loop */
  for(;;)
  {
    manual_task();
    osDelay(10);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartMotorTask */
/**
* @brief Function implementing the MotorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMotorTask */
void StartMotorTask(void const * argument)
{
  /* USER CODE BEGIN StartMotorTask */
  motor_control_task_init();
  /* Infinite loop */
  for(;;)
  {
    motor_control_task();      /* directionQueue(바퀴 속도) → 모터. 자율/수동 공용 */
    osDelay(10);
  }
  /* USER CODE END StartMotorTask */
}

/* USER CODE BEGIN Header_StartButtonTask */
/**
* @brief Function implementing the ButtonTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartButtonTask */
void StartButtonTask(void const * argument)
{
  /* USER CODE BEGIN StartButtonTask */
  /* ButtonTask: 버튼 → btnQue (RUN_STOP으로 주행/정지 전환) */
  button_task_init();
  /* Infinite loop */
  for(;;)
  {
    button_task();
    osDelay(10);
  }
  /* USER CODE END StartButtonTask */
}

/* USER CODE BEGIN Header_StartCommTask */
/**
* @brief Function implementing the CommTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCommTask */
void StartCommTask(void const * argument)
{
  /* USER CODE BEGIN StartCommTask */
  /* CommTask: 블루투스(USART1) / PC(USART2) 수신 -> commQueue */
  comm_task_init();
  /* Infinite loop */
  for(;;)
  {
    comm_task();               /* 내부에서 최대 10ms 대기 */
  }
  /* USER CODE END StartCommTask */
}

/* USER CODE BEGIN Header_StartTask05 */
/**
* @brief Function implementing the DirectionTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask05 */
void StartTask05(void const * argument)
{
  /* USER CODE BEGIN StartTask05 */
  /* DirectionTask (자율 모드): distQue → 방향 판단 → 바퀴 속도 → directionQueue */
  direction_control_init();    /* 필터/상태 초기화. 버튼 누르기 전까지는 정지 */
  osDelay(300);                /* 첫 거리 측정이 들어올 때까지 대기 (그동안 모터는 정지) */
  /* Infinite loop */
  for(;;)
  {
    direction_control_task();
    osDelay(10);
  }
  /* USER CODE END StartTask05 */
}

/* USER CODE BEGIN Header_StartTask06 */
/**
* @brief Function implementing the DistanceTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask06 */
void StartTask06(void const * argument)
{
  /* USER CODE BEGIN StartTask06 */
  /* DistanceTask: 센서 3개 측정 → distQue */
  dist_sensor_task_init();
  /* Infinite loop */
  for(;;)
  {
    dist_sensor_task();        /* 내부에서 osDelay로 대기 */
  }
  /* USER CODE END StartTask06 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  dist_sensor_echoISR(GPIO_Pin);
}

/**
* @brief LcdTask: 주행 상태와 거리를 LCD에 표시 (250ms 주기, 바뀐 글자만 전송)
*/
void StartLcdTask(void const * argument)
{
  if (osMutexWait(lcdMutexHandle, osWaitForever) == osOK) {
    Lcd_init(&hi2c1);
    osMutexRelease(lcdMutexHandle);
  }
  lcd_task_init();
  for(;;)
  {
    lcd_task();                /* 내부에서 osDelay(250) */
  }
}
/* USER CODE END Application */
