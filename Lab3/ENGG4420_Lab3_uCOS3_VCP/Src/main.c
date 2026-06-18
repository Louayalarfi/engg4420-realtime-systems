
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  * @Modified by    : Kevin Dong and Graham Thoms for ENGG*4420 Real-Time Systems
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

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32f4xx_hal.h"
#include "usb_device.h"
#include "gpio.h"

/* user Includes */
#include "includes.h"
// PID Task
#define PID_TASK_STK_SIZE 256u
#define PID_TASK_PRIO     8u      // or lower priority than CommTask

OS_TCB  PIDTaskTCB;
CPU_STK PIDTaskStk[PID_TASK_STK_SIZE];

// ===== WAVEFORM GRAPH GLOBALS =====


// ===== WAVEFORM GRAPH SETTINGS =====
#define GRAPH_X0        10      // left edge of graph
#define GRAPH_WIDTH     200     // width in pixels

// LCD is 240x320 (portrait). Put graph near bottom.
#define GRAPH_Y0        300     // bottom of graph (y from top)
#define GRAPH_HEIGHT    100     // graph height (so graph is y=200..300)

// Voltage range for vertical scaling
#define GRAPH_V_MIN     0.0f
#define GRAPH_V_MAX     5.0f

// Latest voltage from PlantTask
volatile float gDisplayPlantOutput = 0.0f;

// Circular buffer for scrolling graph
static float gWaveBuffer[GRAPH_WIDTH];   // last GRAPH_WIDTH samples
static int   gWaveWriteIndex = 0;        // where next sample will be written
static int   gWaveCount      = 0;        // how many valid samples we have
/* Private variables ---------------------------------------------------------*/
uint8_t RxData[256];
uint32_t data_received = 0;
uint8_t Str4Display[100];
// ===== GLOBAL QUEUES (PID) =====
OS_Q SetPointQ;
OS_Q PIDQ;

// ===== GLOBAL CONTROL VARIABLES =====
     // 0 = MANUAL, 1 = AUTO
float Setpoint = 20.0f;   // default


/* ================= LAB 3 MODE VARIABLES ================= */
volatile int ModeAuto = 0;               // 0 = Manual, 1 = Auto
volatile float PlantInputVoltage = 0.0f; // manual control variable

volatile float PID_Output = 0.0f;
volatile float ManualVoltage = 0.0f;
// placeholder for future PID task
/* ======================================================== */


static  OS_TCB   StartupTaskTCB;
static  CPU_STK  StartupTaskStk[APP_CFG_STARTUP_TASK_STK_SIZE];

static  OS_TCB   CommTaskTCB;
static  CPU_STK  CommTaskStk[APP_CFG_COMM_TASK_STK_SIZE];

static  OS_TCB   BtnTaskTCB;
static  CPU_STK  BtnTaskStk[APP_CFG_BTN_TASK_STK_SIZE];

static  OS_TCB   GuiTaskTCB;
static  CPU_STK  GuiTaskStk[APP_CFG_GUI_TASK_STK_SIZE];

static  OS_TCB	 PlantTaskTCB;
static	CPU_STK	 PlantTaskStk[APP_CFG_PLANT_TASK_STK_SIZE];
OS_Q  	PlantInputQ;

OS_Q   CommQ;


/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* user private function prototypes */
static  void  AppTaskCreate         (void);
static  void  StartupTask (void  *p_arg);
static  void  CommTask (void  *p_arg);
static  void  BtnTask (void  *p_arg);
static  void  GuiTask (void  *p_arg);
static void PIDTask(void *p_arg);

/* added functions for Lab 3 */
static void PlantTask(void *p_arg);
static float TempToVoltage(float temp);
static float VoltageToTemp(float volt);
static  void  DrawWaveformAxes(void);   // <-- make sure it's *static*


/**
  * @brief  The application entry point.
  * @retval None
  */
int main(void)
{

  OS_ERR  os_err;

  /* MCU Configuration----------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  BSP_ClkInit();                                              /* Initialize the main clock                            */
  BSP_IntInit();                                              /* Initialize the interrupt vector table.               */
  BSP_OS_TickInit();                                          /* Initialize kernel tick timer                         */

  Mem_Init();                                                 /* Initialize Memory Managment Module                   */
  CPU_IntDis();                                               /* Disable all Interrupts                               */
  CPU_Init();                                                 /* Initialize the uC/CPU services                       */
  Math_Init();                                                /* Initialize Mathematical Module                       */

  OSInit(&os_err);                                            /* Initialize uC/OS-III                                 */
  if (os_err != OS_ERR_NONE) {
      while (1);
  }

  App_OS_SetAllHooks();                                       /* Set all applications hooks                           */

  OSQCreate(&CommQ,
            "Comm Queue",
             10,
            &os_err);                    					  /* Create COMM Queue         */

  // plant input queue
  OSQCreate(&PlantInputQ,
		  	"Plant Input Queue",
			20,
			&os_err);

  OSTaskCreate(&StartupTaskTCB,                               /* Create the startup task                              */
               "Startup Task",
                StartupTask,
                0u,
                APP_CFG_STARTUP_TASK_PRIO,
               &StartupTaskStk[0u],
                StartupTaskStk[APP_CFG_STARTUP_TASK_STK_SIZE / 10u],
                APP_CFG_STARTUP_TASK_STK_SIZE,
                0u,
                0u,
                0u,
               (OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),
               &os_err);
  if (os_err != OS_ERR_NONE) {
      while (1);
  }

  OSStart(&os_err);                                           /* Start multitasking (i.e. give control to uC/OS-III)  */

  while (DEF_ON) {}                                            /* Should Never Get Here.                               */

}

/**********************************************************************************************************
*                                            STARTUP TASK
*
* Description : This is an example of a startup task.  As mentioned in the book's text, you MUST
*               initialize the ticker only once multitasking has started.
* Arguments   : p_arg   is the argument passed to 'StartupTask()' by 'OSTaskCreate()'.
* Returns     : none
* Notes       : 1) The first line of code is used to prevent a compiler warning because 'p_arg' is not
*                  used.  The compiler should not generate any code for this statement.
*********************************************************************************************************
*/

static  void  StartupTask (void *p_arg)
{
  OS_ERR  os_err;
  (void)p_arg;

  OS_TRACE_INIT();                                            /* Initialize the uC/OS-III Trace recorder              */

  BSP_OS_TickEnable();                                        /* Enable the tick timer and interrupt                  */
  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  HAL_NVIC_DisableIRQ(KEY_BUTTON_EXTI_IRQn);

  MX_USB_DEVICE_Init();

  BSP_LED_Init();
  OSQCreate(&SetPointQ, "Setpoint Queue", 10, &os_err);
  OSQCreate(&PIDQ,      "PID Input Queue", 10, &os_err);


  MX_DMA2D_Init();
  MX_FMC_Init();
  MX_I2C3_Init();
  MX_LTDC_Init();
  MX_SPI5_Init();

  BSP_LCD_Init();
  BSP_LCD_LayerDefaultInit(LCD_BACKGROUND_LAYER, LCD_FRAME_BUFFER);
  BSP_LCD_LayerDefaultInit(LCD_FOREGROUND_LAYER, LCD_FRAME_BUFFER);
  BSP_LCD_SelectLayer(LCD_FOREGROUND_LAYER);
  BSP_LCD_DisplayOn();
  BSP_LCD_Clear(LCD_COLOR_WHITE);

#if OS_CFG_STAT_TASK_EN > 0u
  OSStatTaskCPUUsageInit(&os_err);                            /* Compute CPU capacity with no task running            */
#endif

#ifdef CPU_CFG_INT_DIS_MEAS_EN
  CPU_IntDisMeasMaxCurReset();
#endif

  AppTaskCreate();                                            /* Create Application tasks                             */

  while (DEF_TRUE) {                                          /* Task body, always written as an infinite loop.       */
      BSP_LED_Toggle(0);
      OSTimeDlyHMSM(0u, 0u, 1u, 0u,
                    OS_OPT_TIME_HMSM_STRICT,
                    &os_err);

  }
}

/**********************************************************************************************************
*                                          AppTaskCreate()
*
* Description : Create application tasks.
* Argument(s) : none
* Return(s)   : none
* Caller(s)   : AppTaskStart()
* Note(s)     : none.
*********************************************************************************************************
*/

static  void  AppTaskCreate (void)
{
    OS_ERR  os_err;
    OSTaskCreate(&PIDTaskTCB,
                 "PID Task",
                 PIDTask,
                 0u,
                 PID_TASK_PRIO,
                 &PIDTaskStk[0],
                 (PID_TASK_STK_SIZE / 10),
                 PID_TASK_STK_SIZE,
                 0u,
                 0u,
                 0u,
                 (OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),
                 &os_err);

    OSTaskCreate(&CommTaskTCB,                               /* Create the comm task                              */
                 "Comm Task",
                  CommTask,
                  0u,
                  APP_CFG_COMM_TASK_PRIO,
                 &CommTaskStk[0u],
                  CommTaskStk[APP_CFG_COMM_TASK_STK_SIZE / 10u],
                  APP_CFG_COMM_TASK_STK_SIZE,
                  2u,										// maximum messages to send to this task
                  0u,
                  0u,
                 (OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),
                 &os_err);
    if (os_err != OS_ERR_NONE) {
        while (1);
    }

    OSTaskCreate(&BtnTaskTCB,                               /* Create the comm task                              */
                 "Button Task",
                  BtnTask,
                  0u,
                  APP_CFG_BTN_TASK_PRIO,
                 &BtnTaskStk[0u],
                  BtnTaskStk[APP_CFG_BTN_TASK_STK_SIZE / 10u],
                  APP_CFG_BTN_TASK_STK_SIZE,
                  0u,
                  0u,
                  0u,
                 (OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),
                 &os_err);
    if (os_err != OS_ERR_NONE) {
        while (1);
    }

    OSTaskCreate(&GuiTaskTCB,                               /* Create the comm task                              */
                 "GUI Task",
                  GuiTask,
                  0u,
                  APP_CFG_GUI_TASK_PRIO,
                 &GuiTaskStk[0u],
                  GuiTaskStk[APP_CFG_GUI_TASK_STK_SIZE / 10u],
                  APP_CFG_GUI_TASK_STK_SIZE,
                  0u,
                  0u,
                  0u,
                 (OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),
                 &os_err);
    if (os_err != OS_ERR_NONE) {
        while (1);
    }

    OSTaskCreate(&PlantTaskTCB,
				"Plant Task",
				 PlantTask,
				 0u,
				 APP_CFG_PLANT_TASK_PRIO,
				&PlantTaskStk[0u],
				 PlantTaskStk[APP_CFG_PLANT_TASK_STK_SIZE / 10u],
				 APP_CFG_PLANT_TASK_STK_SIZE,
				 0u,
				 0u,
				 0u,
				(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),
				&os_err);

    if (os_err != OS_ERR_NONE) {
        while (1);
    }
}


/*
*********************************************************************************************************
*                                            COMM TASK
*
* Description : This is an example of a Comm task.  As mentioned in the book's text, you MUST
*               initialize the ticker only once multitasking has started.
* Arguments   : p_arg   is the argument passed to 'StartupTask()' by 'OSTaskCreate()'.
* Returns     : none
* Notes       : 1) The first line of code is used to prevent a compiler warning because 'p_arg' is not
*                  used.  The compiler should not generate any code for this statement.
*********************************************************************************************************
*/
char PlantMsgCopy[50];

static void CommTask(void *p_arg)
{
    OS_ERR       os_err;
    void        *p_msg;
    OS_MSG_SIZE  msg_size = 0;
    CPU_TS       ts;

    Str4Display[0] = '\0';

    (void)p_arg;

#if OS_CFG_STAT_TASK_EN > 0u
    OSStatTaskCPUUsageInit(&os_err);
#endif

#ifdef CPU_CFG_INT_DIS_MEAS_EN
    CPU_IntDisMeasMaxCurReset();
#endif

    while (DEF_TRUE) {

        // Wait for data from USB VCP
        p_msg = OSQPend(&CommQ,
                        0,
                        OS_OPT_PEND_BLOCKING,
                        &msg_size,
                        &ts,
                        &os_err);

        if (msg_size > 0) {
            uint32_t n = msg_size;
            if (n >= sizeof(Str4Display)) n = sizeof(Str4Display) - 1;
            memcpy(Str4Display, p_msg, n);
            Str4Display[n] = '\0';
        }

        //----------------------------------------------------
        // COMMAND PARSER
        //----------------------------------------------------

        if (strncmp((char*)p_msg, "AUTO", 4) == 0) {

            ModeAuto = 1;
            printf("Mode set to AUTO\n\r");
        }

        else if (strncmp((char*)p_msg, "MAN", 3) == 0) {

            ModeAuto = 0;
            printf("Mode set to MANUAL\n\r");
        }

        else if (strncmp((char*)p_msg, "SET ", 4) == 0) {
            Setpoint = strtof(((char*)p_msg) + 4, NULL);
            printf("Setpoint = %0.2f C\n\r", Setpoint);


        }


        else if (strncmp((char*)p_msg, "V ", 2) == 0) {

            // Extract manual voltage number
            ManualVoltage = strtof(((char*)p_msg) + 2, NULL);

            printf("Manual Voltage = %0.2f V\n\r", ManualVoltage);

            // SEND ONLY THE NUMBER TO THE PLANT QUEUE
            char numeric[20];
            snprintf(numeric, sizeof(numeric), "%f", ManualVoltage);

            OSQPost(&PlantInputQ,
                    (void *)numeric,
                    strlen(numeric) + 1,
                    OS_OPT_POST_FIFO,
                    &os_err);

            continue;   // skip generic posting below, this is enough
        }

        //----------------------------------------------------
        // DEFAULT QUEUE POST (ONLY POSTS RAW STRING IF NOT VOLTAGE COMMAND)
        //----------------------------------------------------
        if (msg_size > 0) {

            uint32_t n = msg_size;
            if (n >= sizeof(PlantMsgCopy)) n = sizeof(PlantMsgCopy) - 1;
            memcpy(PlantMsgCopy, p_msg, n);
            PlantMsgCopy[n] = '\0';

            OSQPost(&PlantInputQ,
                    (void *)PlantMsgCopy,
                    n,
                    OS_OPT_POST_FIFO,
                    &os_err);
        }
    }
}



/**********************************************************************************************************
*                                            BUTTON TASK
*
* Description : This is an example of a Button task.
* Arguments   : p_arg   is the argument passed to 'BtnTask()' by 'OSTaskCreate()'.
* Returns     : none
* Notes       : 1) The first line of code is used to prevent a compiler warning because 'p_arg' is not
*                  used.  The compiler should not generate any code for this statement.
*********************************************************************************************************
*/
static void PIDTask(void *p_arg)
{
    OS_ERR      os_err;
    OS_MSG_SIZE msg_size;
    CPU_TS      ts;

    // ----- PID Gains -----
    float K_p = 1.321f;
    float T_i = 0.006f;
    float T_d = 0.002f;
    float T_s = 0.200f / 60.0f;        // sample time converted

    // ----- PID memory -----
    float setPoint = 20.0f;
    float pidInput = 0.0f;            // plant output voltage
    float pidOutput = 0.0f;
    float currentError = 0.0f;
    float errorDelta_1 = 0.0f;
    float errorDelta_2 = 0.0f;
    float errors[2] = {0.0f, 0.0f};

    // Buffer for string to send to PlantInputQ
    char pidMsgString[32];

    (void)p_arg;

    while (DEF_TRUE)
    {
        // ------------------ READ SETPOINT IF AVAILABLE ------------------
        setPoint = Setpoint;   // read the latest global value


        // ------------------ READ PLANT OUTPUT (BLOCKING) ------------------
        void *p_pid_input_msg = OSQPend(&PIDQ,
                                        0,
                                        OS_OPT_PEND_BLOCKING,
                                        &msg_size,
                                        &ts,
                                        &os_err);

        pidInput = *((float *)p_pid_input_msg);

        // Convert temperature setpoint to equivalent voltage
        float setPointVoltage = TempToVoltage(setPoint);

        // ------------------ PID CALCULATION ------------------
        currentError = setPointVoltage - pidInput;
        errorDelta_1 = currentError - errors[0];
        errorDelta_2 = errors[0] - errors[1];

        float changeInOutput =
            K_p * (errorDelta_1 +
                   (currentError * (T_s / T_i)) +
                   (errorDelta_2 * (T_d / T_s)));

        pidOutput += changeInOutput;

        // update stored error values
        errors[1] = errors[0];
        errors[0] = currentError;

        // ------------------ SEND NEW PID VOLTAGE TO PLANT ------------------
        if (ModeAuto == 1)        // AUTO mode
        {
            // convert float → string for PlantTask
            snprintf(pidMsgString, sizeof(pidMsgString), "%0.3f", pidOutput);

            OSQPost(&PlantInputQ,
                    (void *)pidMsgString,
                    strlen(pidMsgString) + 1,
                    OS_OPT_POST_FIFO,
                    &os_err);
        }

        // sample every 200 ms
        OSTimeDlyHMSM(0u, 0u, 0u, 200u,
                      OS_OPT_TIME_HMSM_STRICT,
                      &os_err);
    }
}
static void BtnTask (void *p_arg)
{
    OS_ERR  os_err;
    (void)p_arg;

#if OS_CFG_STAT_TASK_EN > 0u
    OSStatTaskCPUUsageInit(&os_err);
#endif

#ifdef CPU_CFG_INT_DIS_MEAS_EN
    CPU_IntDisMeasMaxCurReset();
#endif

    while (DEF_TRUE) {

        // Poll every 10–20 ms
        OSTimeDlyHMSM(0u, 0u, 0u, 20u,
                      OS_OPT_TIME_HMSM_STRICT,
                      &os_err);

        // Button pressed?
        if (HAL_GPIO_ReadPin(KEY_BUTTON_GPIO_PORT, KEY_BUTTON_PIN) == GPIO_PIN_SET) {

            // Debounce
            OSTimeDlyHMSM(0u, 0u, 0u, 50u,
                          OS_OPT_TIME_HMSM_STRICT,
                          &os_err);

            if (HAL_GPIO_ReadPin(KEY_BUTTON_GPIO_PORT, KEY_BUTTON_PIN) == GPIO_PIN_SET) {

                int oldMode = ModeAuto;     // remember previous mode (0=MANUAL, 1=AUTO)
                ModeAuto    = !ModeAuto;    // toggle

                // Print change to PuTTY
                printf("\r\n[BTN] Mode switched from %s to %s\r\n",
                       oldMode   ? "AUTO"   : "MANUAL",
                       ModeAuto  ? "AUTO"   : "MANUAL");

                // Wait until released (so one toggle per press)
                while (HAL_GPIO_ReadPin(KEY_BUTTON_GPIO_PORT, KEY_BUTTON_PIN) == GPIO_PIN_SET) {
                    OSTimeDlyHMSM(0u, 0u, 0u, 20u,
                                  OS_OPT_TIME_HMSM_STRICT,
                                  &os_err);
                }
            }
        }

    }
}








/**********************************************************************************************************
*                                            GUI TASK
*
* Description : This is the Graphical User Interfae task
* Arguments   : p_arg   is the argument passed to 'GuiTask()' by 'OSTaskCreate()'.
* Returns     : none
* Notes       : 1) The first line of code is used to prevent a compiler warning because 'p_arg' is not
*                  used.  The compiler should not generate any code for this statement.
*********************************************************************************************************
*/
void GuiTask(void *p_arg)
{
    OS_ERR  os_err;
    uint8_t buf[sizeof(Str4Display)];

    static int   graphX        = 0;
    static float prevValueVolt = 0.0f;
    static int   firstFrame    = 1;

    // ---- Running clock state ----
    static uint32_t elapsed_ms = 0;
    static uint32_t hours      = 0;
    static uint32_t minutes    = 0;
    static uint32_t seconds    = 0;

    (void)p_arg;

    while (DEF_TRUE)
    {
        /* ----- Full redraw on first frame or after wrap ----- */
        if (firstFrame) {
            BSP_LCD_Clear(LCD_COLOR_WHITE);                // clear whole screen

            // Static text
            BSP_LCD_SetTextColor(LCD_COLOR_BLUE);
            BSP_LCD_DisplayStringAtLine(1, (uint8_t *)"   Welcome to ");
            BSP_LCD_SetTextColor(LCD_COLOR_GREEN);
            BSP_LCD_DisplayStringAtLine(2, (uint8_t *)"    ENGG4420");
            BSP_LCD_SetTextColor(LCD_COLOR_GREEN);
            BSP_LCD_DisplayStringAtLine(3, (uint8_t *)"Real Time Design");
            BSP_LCD_SetTextColor(LCD_COLOR_RED);
            BSP_LCD_DisplayStringAtLine(5, (uint8_t *)"   (uC/OS-III) ");

            // Draw axes for graph
            BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
            BSP_LCD_DrawHLine(GRAPH_X0, GRAPH_Y0, GRAPH_WIDTH);                  // X axis
            BSP_LCD_DrawVLine(GRAPH_X0, GRAPH_Y0 - GRAPH_HEIGHT, GRAPH_HEIGHT);  // Y axis

            BSP_LCD_DisplayStringAt(GRAPH_X0,
                                    GRAPH_Y0 + 5,
                                    (uint8_t *)"0V",
                                    LEFT_MODE);
            BSP_LCD_DisplayStringAt(GRAPH_X0,
                                    GRAPH_Y0 - GRAPH_HEIGHT - 15,
                                    (uint8_t *)"5V",
                                    LEFT_MODE);

            firstFrame = 0;
        }

        /* ----- Show incoming text from CommTask on line 7 ----- */
        if (Str4Display[0] != '\0') {
            uint32_t n = strlen((char *)Str4Display);
            if (n >= sizeof(buf)) {
                n = sizeof(buf) - 1;   // clamp
            }
            memcpy(buf, Str4Display, n);
            buf[n] = '\0';
            Str4Display[0] = '\0';

            BSP_LCD_SetTextColor(LCD_COLOR_RED);
            BSP_LCD_ClearStringLine(7);
            BSP_LCD_DisplayStringAtLine(7, buf);
        }

        /* -------------------------------------------------------
         * RUNNING CLOCK (HH:MM:SS) ON LINE 8
         * ------------------------------------------------------- */
        // --- running clock based on HAL_GetTick() ---
        static uint32_t lastTick = 0;
        uint32_t now = HAL_GetTick();

        if (lastTick == 0) {
            // first time through
            lastTick = now;
        } else {
            uint32_t diff = now - lastTick;   // ms since last loop
            lastTick = now;

            elapsed_ms += diff;

            while (elapsed_ms >= 1000) {
                elapsed_ms -= 1000;
                seconds++;
                if (seconds >= 60) {
                    seconds = 0;
                    minutes++;
                    if (minutes >= 60) {
                        minutes = 0;
                        hours++;
                        if (hours >= 24) hours = 0;
                    }
                }
            }
        }


        char clockLine[32];
        snprintf(clockLine, sizeof(clockLine),
                 "Time: %02lu:%02lu:%02lu",
                 (unsigned long)hours,
                 (unsigned long)minutes,
                 (unsigned long)seconds);

        BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
        BSP_LCD_ClearStringLine(8);
        BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
        BSP_LCD_DisplayStringAtLine(8, (uint8_t *)clockLine);


        /* ----- Mode display BELOW the clock (line 9) ----- */
        {
            char modeLine[32];
            snprintf(modeLine, sizeof(modeLine), "Mode: %s",
                     ModeAuto ? "AUTO" : "MANUAL");

            BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
            BSP_LCD_ClearStringLine(9);
            BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
            BSP_LCD_DisplayStringAtLine(9, (uint8_t *)modeLine);
        }

        /* ----- Waveform sweep plotting ----- */
        {
            float v = gDisplayPlantOutput;

            if (v < GRAPH_V_MIN) v = GRAPH_V_MIN;
            if (v > GRAPH_V_MAX) v = GRAPH_V_MAX;

            float pv = prevValueVolt;
            if (pv < GRAPH_V_MIN) pv = GRAPH_V_MIN;
            if (pv > GRAPH_V_MAX) pv = GRAPH_V_MAX;

            float scale = (float)GRAPH_HEIGHT / (GRAPH_V_MAX - GRAPH_V_MIN);

            uint16_t x0, x1, y0, y1;

            if (graphX == 0) {
                prevValueVolt = v;
            } else {
                x0 = GRAPH_X0 + graphX - 1;
                x1 = GRAPH_X0 + graphX;

                y0 = GRAPH_Y0 - (uint16_t)((pv - GRAPH_V_MIN) * scale);
                y1 = GRAPH_Y0 - (uint16_t)((v  - GRAPH_V_MIN) * scale);

                BSP_LCD_SetTextColor(LCD_COLOR_RED);
                BSP_LCD_DrawLine(x0, y0, x1, y1);

                prevValueVolt = v;
            }

            graphX++;

            if (graphX >= GRAPH_WIDTH) {
                graphX     = 0;
                firstFrame = 1;   // forces full redraw next loop
            }
        }

        /* Match plant sample time (200 ms) */
        OSTimeDlyHMSM(0u, 0u, 0u, 200u,
                      OS_OPT_TIME_HMSM_STRICT,
                      &os_err);
    }
}





/**********************************************************************************************************
*                                            Plant TASK
*
* Description : This task is the discretized transfer function of the Hot Air Plant from Lab 1 & 2, producing:
*
* 				 		  0.119217
* 				H(z) = ---------------
* 						z - 0.904837
*
* 				using settings:
*
* 				 - Sample Time = 200ms
*				 - Blower opening = 50
*
* Arguments   : p_arg   is the argument passed to 'PlantTask()' by 'OSTaskCreate()'.
* Returns     : none
* Notes       : 1) 	You must tune your PID gains in LabVIEW with the above settings (in Description),
* 					so that those gains will work when used within your PID Task
*
* 				2)  float plant_intput --> input to descretized transfer function / plant
* 				    float plant_output --> output of descretized transfer function / plant
*********************************************************************************************************
*/


static float prev_plant_output = 0.0f;
static float plant_input       = 0.0f;
static float gPlantOutputForPID = 0.0f;   // global for PID queue

static void PlantTask(void *p_arg)
{
    OS_ERR      os_err;
    void       *p_msg;
    OS_MSG_SIZE msg_size;
    CPU_TS      ts;

    float plant_output = 0.0f;

    (void)p_arg;

    while (DEF_TRUE)
    {
        //----------------------------------------------------
        // READ COMMANDED VOLTAGE FROM PlantInputQ
        //----------------------------------------------------
        p_msg = OSQPend(&PlantInputQ,
                        0,
                        OS_OPT_PEND_NON_BLOCKING,   // don't block
                        &msg_size,
                        &ts,
                        &os_err);

        if ((os_err == OS_ERR_NONE) && (msg_size > 0)) {
            // Message is a null-terminated string like "1.500"
            plant_input = strtof((char *)p_msg, NULL);
        } else {
            // No new command:
            //  - in MANUAL → follow ManualVoltage
            //  - in AUTO   → keep previous plant_input
            if (ModeAuto == 0) {
                plant_input = ManualVoltage;
            }
        }

        //----------------------------------------------------
        // DISCRETE PLANT TRANSFER FUNCTION
        //      y[n] = 0.119217 * u[n] + 0.904837 * y[n-1]
        //----------------------------------------------------
        plant_output = 0.119217f * plant_input + 0.904837f * prev_plant_output;

        // Print result to terminal (keep if you like)
        printf("uC/OS - Plant Input : %0.3f Volts ----------- "
               "Plant Output : %0.3f Volts \\ %0.3f C\n\r",
               plant_input,
               plant_output,
               VoltageToTemp(plant_output));

        // Update memory for next step
        prev_plant_output   = plant_output;

        // For LCD waveform
        gDisplayPlantOutput = plant_output;

        //----------------------------------------------------
        // POST PLANT OUTPUT TO PIDQ (for PIDTask)
        //  Use a global so the pointer stays valid
        //----------------------------------------------------
        gPlantOutputForPID = plant_output;

        OSQPost(&PIDQ,
                (void *)&gPlantOutputForPID,
                sizeof(float),
                OS_OPT_POST_FIFO,
                &os_err);

        //----------------------------------------------------
        // SAMPLE TIME: 200 ms
        //----------------------------------------------------
        OSTimeDlyHMSM(0u, 0u, 0u, 200u,
                      OS_OPT_TIME_HMSM_STRICT,
                      &os_err);
    }
}





/**********************************************************************************************************
*
*            						HELPER FUNCTIONS
*
*********************************************************************************************************
*/


/*
 * Lab 1 & 2 temp/voltage relationship
 * using polynomial order 2
 */

static float TempToVoltage(float temp){
	return -0.0015*pow(temp,2) + 0.3319*temp - 6.9173;
}
static void DrawWaveformAxes(void)
{
    // Clear only the graph rectangle
    BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
    BSP_LCD_FillRect(GRAPH_X0,
                     GRAPH_Y0 - GRAPH_HEIGHT,
                     GRAPH_WIDTH,
                     GRAPH_HEIGHT);

    // Draw axes in black
    BSP_LCD_SetTextColor(LCD_COLOR_BLACK);

    // X axis (time)
    BSP_LCD_DrawHLine(GRAPH_X0,
                      GRAPH_Y0,
                      GRAPH_WIDTH);

    // Y axis (voltage)
    BSP_LCD_DrawVLine(GRAPH_X0,
                      GRAPH_Y0 - GRAPH_HEIGHT,
                      GRAPH_HEIGHT);

    // Simple labels
    BSP_LCD_DisplayStringAt(GRAPH_X0,
                            GRAPH_Y0 + 5,
                            (uint8_t *)"0V",
                            LEFT_MODE);

    BSP_LCD_DisplayStringAt(GRAPH_X0,
                            GRAPH_Y0 - GRAPH_HEIGHT - 15,
                            (uint8_t *)"5V",
                            LEFT_MODE);
}



static float VoltageToTemp(float volt){
	return 0.3053*pow(volt,2) + 2.2602*volt + 25.287;
}




/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{

  RCC_OscInitTypeDef RCC_OscInitStruct;
  RCC_ClkInitTypeDef RCC_ClkInitStruct;

    /**Configure the main internal regulator output voltage
    */
  __HAL_RCC_PWR_CLK_ENABLE();

  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /**Initializes the CPU, AHB and APB busses clocks
    */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    _Error_Handler(__FILE__, __LINE__);
  }

    /**Initializes the CPU, AHB and APB busses clocks
    */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    _Error_Handler(__FILE__, __LINE__);
  }

#if 0
  /**Configure the Systick interrupt time
    */
  HAL_SYSTICK_Config(HAL_RCC_GetHCLKFreq()/1000);

    /**Configure the Systick
    */
  HAL_SYSTICK_CLKSourceConfig(SYSTICK_CLKSOURCE_HCLK);

  /* SysTick_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
#endif
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */

/**
  * @brief  This function is executed in case of error occurrence.
  * @param  file: The file name as string.
  * @param  line: The line in file as a number.
  * @retval None
  */
void _Error_Handler(char *file, int line)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  while(1)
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
void assert_failed(uint8_t* file, uint32_t line)
{ 
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/**
  * @}
  */
#define USE_VCP 1
#define USE_MYMUTEX 0
#if USE_VCP
#ifdef __GNUC__
/* With GCC/RAISONANCE, small printf (option LD Linker->Libraries->Small printf
set to 'Yes') calls __io_putchar() */
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
int __io_putchar(int ch);
int _write(int file,char *ptr, int len)
{
 int DataIdx;
#if USE_MYMUTEX
 static	OS_MUTEX           MyMutex;
 OS_ERR  os_err;
 CPU_TS  ts;
		// use mutex to protect VCP access
		OSMutexPend((OS_MUTEX *)&MyMutex,
				  (OS_TICK   )0,
				  (OS_OPT    )OS_OPT_PEND_BLOCKING,
				  (CPU_TS   *)&ts,
				  (OS_ERR   *)&os_err);
#endif
 for(DataIdx= 0; DataIdx< len; DataIdx++)
 {
 __io_putchar(*ptr++);
 }
#if USE_MYMUTEX
		OSMutexPost((OS_MUTEX *)&MyMutex,
				  (OS_OPT    )OS_OPT_POST_NONE,
				  (OS_ERR   *)&os_err);
#endif
 return len;
}
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif /* __GNUC__ */

PUTCHAR_PROTOTYPE
{
	while(CDC_Transmit_HS((uint8_t *)&ch, 1) != USBD_OK);
	return ch;
}

#else
#ifdef __GNUC__
int _write(int32_t file, uint8_t *ptr, int32_t len)
{
	/* Implement your write code here, this is used by puts and printf for example */
	/* return len; */
	int i;
	for(i=0; i<len; i++)
		ITM_SendChar(*ptr++);
	return len;
}
#endif
volatile int32_t ITM_RxBuffer = ITM_RXBUFFER_EMPTY;

int fputc(int ch, FILE *f) {
  return (ITM_SendChar(ch));
}

int fgetc(FILE *f) {                /* blocking */
  while (ITM_CheckChar() != 1);
  return (ITM_ReceiveChar());
}

#endif


/******END OF FILE****/
