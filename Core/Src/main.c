/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : EPB (Electronic Parking Brake) - step 4: queue + state machine
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os2.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* Commands sent from InputTask to ControlTask through the queue */
typedef enum { CMD_APPLY = 1, CMD_RELEASE } Cmd_t;

/* Brake state machine states */
typedef enum { ST_RELEASED, ST_APPLYING, ST_APPLIED, ST_RELEASING, ST_FAULT } BrakeState_t;
/* Monitoring data shared between ControlTask, ActuatorTask and MonitorTask */
typedef struct {
  uint32_t speed;        /* simulated speed at the start of the operation */
  uint32_t opStartTick;  /* tick when the operation started (op time)     */
  uint8_t  opActive;     /* 1 = operation in progress, not yet confirmed  */
  uint8_t  faultFlag;    /* set by MonitorTask on actuator timeout        */
  uint32_t opCount;      /* operations confirmed by the actuator          */
  uint32_t detectMs;     /* time MonitorTask took to detect the stall     */
} SharedData_t;
/* Period statistics of a periodic task (all times in microseconds) */
typedef struct {
  uint32_t lastCycles;   /* DWT counter at the previous wake-up */
  uint8_t  valid;        /* 0 until the first wake-up has been recorded */
  uint32_t count;        /* number of periods measured */
  uint32_t minUs;        /* shortest measured period */
  uint32_t maxUs;        /* longest measured period */
  uint32_t sumUs;        /* sum of periods (average = sumUs / count) */
  uint32_t maxDevUs;     /* largest |period - nominal| = worst-case jitter */
} JitterStat_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Task notifications (CMSIS thread flags) */
#define FLAG_START  0x01U   /* ControlTask  -> ActuatorTask : start movement */
#define FLAG_DONE   0x01U   /* ActuatorTask -> ControlTask  : movement confirmed */

#define ACTUATOR_MOVE_MS     1000U   /* simulated movement time */
#define CONTROL_TIMEOUT_MS   2000U   /* ControlTask waits for confirmation */
/* One debug GPIO per task: toggled at each execution, for the logic analyzer */
#define DBG_INPUT()    HAL_GPIO_TogglePin(GPIOE, GPIO_PIN_7)
#define DBG_CONTROL()  HAL_GPIO_TogglePin(GPIOE, GPIO_PIN_8)
#define DBG_ACTUATOR() HAL_GPIO_TogglePin(GPIOE, GPIO_PIN_9)
#define DBG_MONITOR()  HAL_GPIO_TogglePin(GPIOE, GPIO_PIN_10)

/* LEDs (STM32F4 Discovery) */
#define LED_GREEN_PIN   GPIO_PIN_12   /* brake released  */
#define LED_ORANGE_PIN  GPIO_PIN_13   /* actuator moving */
#define LED_RED_PIN     GPIO_PIN_14   /* FAULT           */
#define LED_BLUE_PIN    GPIO_PIN_15   /* brake applied   */
#define FLAG_OPSTART        0x01U    /* ControlTask -> MonitorTask: operation started */
#define MONITOR_TIMEOUT_MS  1500U    /* MonitorTask supervision timeout */

#define LOCK()    osMutexAcquire(sharedLock, osWaitForever)
#define UNLOCK()  osMutexRelease(sharedLock)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for InputTask */
osThreadId_t InputTaskHandle;
const osThreadAttr_t InputTask_attributes = {
  .name = "InputTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,   /* P3 */
};
/* Definitions for ControlTask */
osThreadId_t ControlTaskHandle;
const osThreadAttr_t ControlTask_attributes = {
  .name = "ControlTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,        /* P2 */
};
/* Definitions for ActuatorTask */
osThreadId_t ActuatorTaskHandle;
const osThreadAttr_t ActuatorTask_attributes = {
  .name = "ActuatorTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,        /* P2 */
};
/* Definitions for MonitorTask */
osThreadId_t MonitorTaskHandle;
const osThreadAttr_t MonitorTask_attributes = {
  .name = "MonitorTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,          /* P4 */
};
/* USER CODE BEGIN PV */
osMessageQueueId_t cmdQueue;                  /* InputTask -> ControlTask */
volatile BrakeState_t brakeState = ST_RELEASED;
volatile uint32_t simSpeed = 0;               /* test hook: simulated vehicle speed (edit in Live Expressions) */
volatile uint32_t rejectCount = 0;            /* number of rejected commands */
volatile uint32_t stallInject = 0;   /* test hook: 1 = actuator never confirms */
volatile uint32_t faultReset  = 0;   /* test hook: set to 1 to leave FAULT */
osMutexId_t sharedLock;                 /* protects "shared" */
SharedData_t shared = {0};
volatile uint32_t controlFaultMs = 0;   /* time ControlTask took to declare FAULT */
volatile uint32_t opStartCount   = 0;   /* "op started" notifications seen by MonitorTask */
JitterStat_t inputJit   = { .minUs = 0xFFFFFFFFU };
JitterStat_t monitorJit = { .minUs = 0xFFFFFFFFU };
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
void StartDefaultTask(void *argument);
void StartInputTask(void *argument);
void StartControlTask(void *argument);
void StartActuatorTask(void *argument);
void StartMonitorTask(void *argument);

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
  /* USER CODE BEGIN 2 */
  /* Initial state is RELEASED: green LED on at boot */
  HAL_GPIO_WritePin(GPIOD, LED_GREEN_PIN, GPIO_PIN_SET);
  /* Enable the Cortex-M4 DWT cycle counter (1 cycle = 1/168 us) */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
  /* USER CODE END 2 */
  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  const osMutexAttr_t sharedLock_attr = {
    .name = "sharedLock",
    .attr_bits = osMutexPrioInherit      /* priority inheritance */
  };
  sharedLock = osMutexNew(&sharedLock_attr);
  if (sharedLock == NULL) { Error_Handler(); }
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* Command queue: 8 items of 1 byte */
  cmdQueue = osMessageQueueNew(8, sizeof(uint8_t), NULL);

  if (cmdQueue == NULL)
  {
      Error_Handler();
  }
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of InputTask */
  InputTaskHandle = osThreadNew(StartInputTask, NULL, &InputTask_attributes);

  /* creation of ControlTask */
  ControlTaskHandle = osThreadNew(StartControlTask, NULL, &ControlTask_attributes);

  /* creation of ActuatorTask */
  ActuatorTaskHandle = osThreadNew(StartActuatorTask, NULL, &ActuatorTask_attributes);

  /* creation of MonitorTask */
  MonitorTaskHandle = osThreadNew(StartMonitorTask, NULL, &MonitorTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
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
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PD12 PD13 PD14 PD15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* Debug pins PE7..PE10 (one per task, for the logic analyzer).
     Kept here so they survive code regeneration even if not set in the .ioc. */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* Green/blue follow the brake state. Red is driven by MonitorTask. */
static void UpdateStatusLeds(void)
{
  HAL_GPIO_WritePin(GPIOD, LED_GREEN_PIN, (brakeState == ST_RELEASED) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOD, LED_BLUE_PIN,  (brakeState == ST_APPLIED)  ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
/* Called once per wake-up, right after osDelayUntil() returns */
static void JitterUpdate(JitterStat_t *s, uint32_t nominalUs)
{
  uint32_t now = DWT->CYCCNT;

  if (s->valid)
  {
    /* unsigned subtraction stays correct across a counter wrap */
    uint32_t us  = (now - s->lastCycles) / (SystemCoreClock / 1000000U);
    uint32_t dev = (us > nominalUs) ? (us - nominalUs) : (nominalUs - us);

    if (us < s->minUs) s->minUs = us;
    if (us > s->maxUs) s->maxUs = us;
    if (dev > s->maxDevUs) s->maxDevUs = dev;
    s->sumUs += us;
    s->count++;
  }
  s->lastCycles = now;
  s->valid = 1;
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Unused in the EPB design */
  for(;;)
  {
    osDelay(1000);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartInputTask */
/**
* @brief InputTask (P3, 20 ms): samples and debounces the button,
*        sends APPLY/RELEASE commands to ControlTask through the queue.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartInputTask */
void StartInputTask(void *argument)
{
  /* USER CODE BEGIN StartInputTask */
  uint32_t next = osKernelGetTickCount();   /* reference for exact periodic wake-up */
  uint8_t last = 0;        /* previous raw sample */
  uint8_t stable = 0;      /* number of consecutive identical samples */
  uint8_t debounced = 0;   /* debounced button level */
  uint8_t cmd;

  for(;;)
  {
    next += 20;
    osDelayUntil(next);    /* exact 20 ms period, no drift */
    DBG_INPUT();
    JitterUpdate(&inputJit, 20000U);
    uint8_t raw = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET);

    /* Debounce: the level must be identical for 3 samples (60 ms) */
    if (raw == last) { if (stable < 3) stable++; }
    else { stable = 0; last = raw; }

    if (stable == 3 && raw != debounced)
    {
      debounced = raw;
      if (debounced)   /* act on the press, not on the release */
      {
        cmd = (brakeState == ST_APPLIED) ? CMD_RELEASE : CMD_APPLY;
        osMessageQueuePut(cmdQueue, &cmd, 0, 0);   /* never blocks */
      }
    }
  }
  /* USER CODE END StartInputTask */
}

/* USER CODE BEGIN Header_StartControlTask */
/**
* @brief ControlTask (P2, event-driven): checks each request and updates
*        the brake state machine. Invalid requests are rejected.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartControlTask */
void StartControlTask(void *argument)
{
  /* USER CODE BEGIN StartControlTask */
	  uint8_t cmd;
	  uint32_t flags;
	  uint32_t t0;

	  for(;;)
	  {
	    osStatus_t st = osMessageQueueGet(cmdQueue, &cmd, NULL, 50);

	    if (st == osOK)
	    {
	      DBG_CONTROL();

	      if (cmd == CMD_APPLY && brakeState == ST_RELEASED && simSpeed == 0)
	        brakeState = ST_APPLYING;
	      else if (cmd == CMD_RELEASE && brakeState == ST_APPLIED)
	        brakeState = ST_RELEASING;
	      else
	      {
	        rejectCount++;
	        continue;
	      }

	      UpdateStatusLeds();

	      /* Publish the start of the operation in the shared data */
	      t0 = osKernelGetTickCount();
	      LOCK();
	      shared.opActive    = 1;
	      shared.opStartTick = t0;
	      shared.speed       = simSpeed;
	      UNLOCK();

	      osThreadFlagsSet(MonitorTaskHandle, FLAG_OPSTART);   /* "operation started" */
	      osThreadFlagsClear(FLAG_DONE);
	      osThreadFlagsSet(ActuatorTaskHandle, FLAG_START);
	      flags = osThreadFlagsWait(FLAG_DONE, osFlagsWaitAny, CONTROL_TIMEOUT_MS);

	      if (flags == osFlagsErrorTimeout)
	      {
	        brakeState = ST_FAULT;                              /* fail-safe */
	        controlFaultMs = osKernelGetTickCount() - t0;
	      }
	      else
	        brakeState = (brakeState == ST_APPLYING) ? ST_APPLIED : ST_RELEASED;

	      UpdateStatusLeds();
	    }
	    else if (brakeState == ST_FAULT && faultReset)
	    {
	      faultReset = 0;
	      LOCK();
	      shared.faultFlag = 0;
	      shared.opActive  = 0;
	      UNLOCK();
	      brakeState = ST_APPLIED;
	      UpdateStatusLeds();
	    }
	  }
  /* USER CODE END StartControlTask */
}

/* USER CODE BEGIN Header_StartActuatorTask */
/**
* @brief ActuatorTask (P2): placeholder for now. It will simulate the ~1 s
*        brake movement in the next step.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartActuatorTask */
void StartActuatorTask(void *argument)
{
  /* USER CODE BEGIN StartActuatorTask */
	  for(;;)
	  {
	    osThreadFlagsWait(FLAG_START, osFlagsWaitAny, osWaitForever);
	    DBG_ACTUATOR();

	    HAL_GPIO_WritePin(GPIOD, LED_ORANGE_PIN, GPIO_PIN_SET);
	    osDelay(ACTUATOR_MOVE_MS);
	    HAL_GPIO_WritePin(GPIOD, LED_ORANGE_PIN, GPIO_PIN_RESET);

	    if (!stallInject)
	    {
	      LOCK();                       /* update the monitoring data */
	      shared.opActive = 0;
	      shared.opCount++;
	      UNLOCK();
	      osThreadFlagsSet(ControlTaskHandle, FLAG_DONE);
	    }
	    /* stall: nothing is updated and nothing is confirmed */
	  }
  /* USER CODE END StartActuatorTask */
}

/* USER CODE BEGIN Header_StartMonitorTask */
/**
* @brief MonitorTask (P4, 100 ms): placeholder for now. It will supervise
*        the actuator (1500 ms timeout) in a later step.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMonitorTask */
void StartMonitorTask(void *argument)
{
  /* USER CODE BEGIN StartMonitorTask */
	  uint32_t next = osKernelGetTickCount();
	  SharedData_t local;

	  for(;;)
	  {
	    next += 100;
	    osDelayUntil(next);                   /* exact 100 ms period */
	    DBG_MONITOR();
	    JitterUpdate(&monitorJit, 100000U);
	    /* Notification from ControlTask (non-blocking check) */
	    uint32_t r = osThreadFlagsWait(FLAG_OPSTART, osFlagsWaitAny, 0);
	    if ((r & 0x80000000U) == 0U) opStartCount++;

	    /* Take a consistent copy of the shared data */
	    LOCK();
	    local = shared;
	    UNLOCK();

	    uint32_t now = osKernelGetTickCount();
	    if (local.opActive && !local.faultFlag &&
	        (now - local.opStartTick) >= MONITOR_TIMEOUT_MS)
	    {
	      LOCK();
	      shared.faultFlag = 1;
	      shared.detectMs  = now - local.opStartTick;
	      UNLOCK();
	      local.faultFlag = 1;
	    }

	    /* MonitorTask drives the FAULT LED */
	    HAL_GPIO_WritePin(GPIOD, LED_RED_PIN,
	        (local.faultFlag || brakeState == ST_FAULT) ? GPIO_PIN_SET : GPIO_PIN_RESET);
	  }
  /* USER CODE END StartMonitorTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
