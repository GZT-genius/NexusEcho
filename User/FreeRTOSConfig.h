#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/* ==========================================================================
 * FreeRTOSConfig.h  —  STM32F103ZET6（野火指南者，72MHz）配置
 * FreeRTOS-Kernel V11.3.1，移植层：portable/GCC/ARM_CM3（ARMClang 同样适用）
 * ========================================================================== */

/* ------------------------------ 时钟与节拍 ------------------------------ */
#define configCPU_CLOCK_HZ                      ( 72000000UL )
#define configTICK_RATE_HZ                      ( ( TickType_t ) 1000 )  /* 1ms 一个节拍 */
#define configTICK_TYPE_WIDTH_IN_BITS           TICK_TYPE_WIDTH_32_BITS

/* ------------------------------ 调度与内核 ------------------------------ */
#define configUSE_PREEMPTION                    1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1
#define configUSE_TIME_SLICING                  1
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configMAX_PRIORITIES                    ( 5 )
#define configMINIMAL_STACK_SIZE                ( ( unsigned short ) 128 )   /* 128 字 = 512 字节 */
#define configTOTAL_HEAP_SIZE                   ( ( size_t ) ( 24 * 1024 ) )  /* heap_4，24KB（GUI/MQTT 栈加大） */
#define configMAX_TASK_NAME_LEN                 ( 16 )
#define configIDLE_SHOULD_YIELD                 1
#define configUSE_TASK_NOTIFICATIONS            1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES   1
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             0
#define configUSE_COUNTING_SEMAPHORES           0
#define configQUEUE_REGISTRY_SIZE               0
#define configUSE_QUEUE_SETS                    0
#define configUSE_TIMERS                        0
#define configUSE_CO_ROUTINES                   0
#define configMAX_CO_ROUTINE_PRIORITIES         1
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS 0
#define configUSE_TRACE_FACILITY                0
#define configUSE_STATS_FORMATTING_FUNCTIONS    0
#define configSUPPORT_STATIC_ALLOCATION         0
#define configSUPPORT_DYNAMIC_ALLOCATION        1

/* 栈溢出检查：检测到后进入 vApplicationStackOverflowHook（main.c 里定义） */
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_MALLOC_FAILED_HOOK            0

/* ------------------------------ 中断优先级 ------------------------------
 * Cortex-M3 只有 4 位有效优先级（0~15，数字越大优先级越低）。
 * configKERNEL_INTERRUPT_PRIORITY   = 15：SysTick / PendSV 用最低优先级
 * configMAX_SYSCALL_INTERRUPT_PRIORITY = 5：数值 >= 5 的中断才能调用
 *   xQueueSendFromISR() 这类 FromISR API（本工程串口/按键中断设为 6）。
 * 工程里必须先调用 NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4)。
 * ---------------------------------------------------------------------- */
#define configPRIO_BITS                         4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY         15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY    5
#define configKERNEL_INTERRUPT_PRIORITY         ( configLIBRARY_LOWEST_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )
#define configMAX_SYSCALL_INTERRUPT_PRIORITY    ( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )

/* ------------------------------ 中断向量映射 -----------------------------
 * 工程未编译 stm32f10x_it.c，startup 里的 SVC_Handler / PendSV_Handler /
 * SysTick_Handler 是弱定义；把 port.c 里的三个函数映射成同名强定义。
 * ---------------------------------------------------------------------- */
#define vPortSVCHandler                         SVC_Handler
#define xPortPendSVHandler                      PendSV_Handler
#define xPortSysTickHandler                     SysTick_Handler

/* ------------------------------ API 开关 ------------------------------ */
#define INCLUDE_vTaskPrioritySet                1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_vTaskDelete                     1
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_xTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_uxTaskGetStackHighWaterMark     0
#define INCLUDE_xTaskGetIdleTaskHandle          0
#define INCLUDE_eTaskGetState                   0
#define INCLUDE_xTimerPendFunctionCall          0
#define INCLUDE_xTaskAbortDelay                 0
#define INCLUDE_xTaskGetHandle                  0
#define INCLUDE_xQueueGetMutexHolder            0
#define INCLUDE_xSemaphoreGetMutexHolder        0
#define INCLUDE_xTaskResumeFromISR              0

/* ------------------------------ 断言 ------------------------------ */
#define configASSERT( x ) \
    if( ( x ) == 0 ) { taskDISABLE_INTERRUPTS(); for( ;; ); }

#endif /* FREERTOS_CONFIG_H */