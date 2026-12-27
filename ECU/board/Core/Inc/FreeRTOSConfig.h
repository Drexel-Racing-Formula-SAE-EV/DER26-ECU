/* USER CODE BEGIN Header */
/*
 * FreeRTOS Kernel V11.3.1
 * Portion Copyright (C) 2017 Amazon.com, Inc. or its affiliates.  All Rights Reserved.
 * Portion Copyright (C) 2019 StMicroelectronics, Inc.  All Rights Reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy of
 * this software and associated documentation files (the "Software"), to deal in
 * the Software without restriction, including without limitation the rights to
 * use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of
 * the Software, and to permit persons to whom the Software is furnished to do so,
 * subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS
 * FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
 * COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * http://www.FreeRTOS.org
 * http://aws.amazon.com/freertos
 *
 * 1 tab == 4 spaces!
 */
/* USER CODE END Header */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/*-----------------------------------------------------------
 * Application specific definitions.
 *
 * These definitions should be adjusted for your particular hardware and
 * application requirements.
 *
 * These parameters and more are described within the 'configuration' section of the
 * FreeRTOS API documentation available on the FreeRTOS.org web site.
 *
 * See http://www.freertos.org/a00110.html
 *----------------------------------------------------------*/

/* USER CODE BEGIN Includes */
/* Section where include file can be added */
/* USER CODE END Includes */

/* Ensure definitions are only used by the compiler, and not by the assembler. */
#if defined(__ICCARM__) || defined(__CC_ARM) || defined(__GNUC__)
  #include <stdint.h>
  extern uint32_t SystemCoreClock;
#endif
#define configENABLE_FPU                         1
#define configENABLE_MPU                         0

#define configUSE_PREEMPTION                     1
#define configSUPPORT_STATIC_ALLOCATION          1
#define configSUPPORT_DYNAMIC_ALLOCATION         0
#define configUSE_IDLE_HOOK                      0
#define configUSE_TICK_HOOK                      0
#define configCPU_CLOCK_HZ                       ( SystemCoreClock )
#define configTICK_RATE_HZ                       ((TickType_t)1000)
#define configMAX_PRIORITIES                     ( 56 )
#define configMINIMAL_STACK_SIZE                 ((uint16_t)256)
#define configTOTAL_HEAP_SIZE                    ((size_t)1024)
/* The ECU uses a static-only kernel configuration. The generated heap_4.c
 * file remains in the repository for CubeMX compatibility but is excluded
 * from the target build while dynamic allocation is disabled. */
#define configMAX_TASK_NAME_LEN                  ( 16 )
#define configUSE_TRACE_FACILITY                 1
#define configUSE_16_BIT_TICKS                   0
#define configUSE_MUTEXES                        1
#define configQUEUE_REGISTRY_SIZE                8
#define configCHECK_FOR_STACK_OVERFLOW           2
#define configUSE_MALLOC_FAILED_HOOK             1
#define configUSE_RECURSIVE_MUTEXES              1
#define configUSE_COUNTING_SEMAPHORES            1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION  0
/* USER CODE BEGIN MESSAGE_BUFFER_LENGTH_TYPE */
/* Defaults to size_t for backward compatibility, but can be changed
   if lengths will always be less than the number of bytes in a size_t. */
#define configMESSAGE_BUFFER_LENGTH_TYPE         size_t
/* USER CODE END MESSAGE_BUFFER_LENGTH_TYPE */

/* Co-routine definitions. */
#define configUSE_CO_ROUTINES                    0
#define configMAX_CO_ROUTINE_PRIORITIES          ( 2 )

/* Software timer definitions. */
#define configUSE_TIMERS                         1
#define configTIMER_TASK_PRIORITY                ( 2 )
#define configTIMER_QUEUE_LENGTH                 10
#define configTIMER_TASK_STACK_DEPTH             512

/* The following flag must be enabled only when using newlib */
#ifndef configUSE_NEWLIB_REENTRANT
#define configUSE_NEWLIB_REENTRANT          1
#endif

/* Set the following definitions to 1 to include the API function, or zero
to exclude the API function. */
#define INCLUDE_vTaskPrioritySet             1
#define INCLUDE_uxTaskPriorityGet            1
#define INCLUDE_vTaskDelete                  1
#define INCLUDE_vTaskCleanUpResources        0
#define INCLUDE_vTaskSuspend                 1
#define INCLUDE_vTaskDelayUntil              1
#define INCLUDE_vTaskDelay                   1
#define INCLUDE_xTaskGetSchedulerState       1
#define INCLUDE_xTimerPendFunctionCall       1
#define INCLUDE_xQueueGetMutexHolder         1
#define INCLUDE_uxTaskGetStackHighWaterMark  1
#define INCLUDE_eTaskGetState                1
#define INCLUDE_xTaskAbortDelay              1

/* Needed by the kernel and the CMSIS wrapper since version 11. */
#define CMSIS_device_header "stm32f7xx.h"
#if !defined(ECU_LOGGER_CONTAINED) || !ECU_LOGGER_CONTAINED
#define configKERNEL_PROVIDED_STATIC_MEMORY      1  /* idle and timer task; else in logger_guard.c */
#endif
#define configUSE_OS2_THREAD_ENUMERATE           0  /* it wants a heap */

/*
 * The CMSIS-RTOS V2 FreeRTOS wrapper is dependent on the heap implementation used
 * by the application thus the correct define need to be enabled below
 */
#if (configSUPPORT_DYNAMIC_ALLOCATION == 1)
#define USE_FreeRTOS_HEAP_4
#endif

/* Cortex-M specific definitions. */
#ifdef __NVIC_PRIO_BITS
 /* __BVIC_PRIO_BITS will be specified when CMSIS is being used. */
 #define configPRIO_BITS         __NVIC_PRIO_BITS
#else
 #define configPRIO_BITS         4
#endif

/* The lowest interrupt priority that can be used in a call to a "set priority"
function. */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY   15

/* The highest interrupt priority that can be used by any interrupt service
routine that makes calls to interrupt safe FreeRTOS API functions.  DO NOT CALL
INTERRUPT SAFE FREERTOS API FUNCTIONS FROM ANY INTERRUPT THAT HAS A HIGHER
PRIORITY THAN THIS! (higher priorities are lower numeric values. */
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5

/* Interrupt priorities used by the kernel port layer itself.  These are generic
to all Cortex-M ports, and do not rely on any particular library functions. */
#define configKERNEL_INTERRUPT_PRIORITY 		( configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )
/* !!!! configMAX_SYSCALL_INTERRUPT_PRIORITY must not be set to zero !!!!
See http://www.FreeRTOS.org/RTOS-Cortex-M3-M4.html. */
#define configMAX_SYSCALL_INTERRUPT_PRIORITY 	( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )

/* Normal assert() semantics without relying on the provision of an assert.h
header file. */
/* USER CODE BEGIN 1 */
extern void ecu_force_safe_outputs(void);
extern void ecu_crash_assert(uint32_t line);
#define configASSERT( x ) if ((x) == 0) {ecu_force_safe_outputs(); taskDISABLE_INTERRUPTS(); ecu_crash_assert(__LINE__); for( ;; );}
/* USER CODE END 1 */

/* Definitions that map the FreeRTOS port interrupt handlers to their CMSIS
standard names. */
#define vPortSVCHandler    SVC_Handler
#define xPortPendSVHandler PendSV_Handler

/* IMPORTANT: This define is commented when used with STM32Cube firmware, when the timebase source is SysTick,
              to prevent overwriting SysTick_Handler defined within STM32Cube HAL */

#define xPortSysTickHandler SysTick_Handler
/* The kernel's own handler is SysTick_Handler: leave out the one of the CMSIS wrapper. */
#define USE_CUSTOM_SYSTICK_HANDLER_IMPLEMENTATION 1

/* USER CODE BEGIN Defines */
/* Section where parameter definitions can be added (for instance, to override default ones in FreeRTOS.h) */
#define configRECORD_STACK_HIGH_ADDRESS          1  /* shared/diag/call_stack.c */
#define INCLUDE_xTaskGetIdleTaskHandle           1
#if defined(ECU_CRASH_DUMP) && ECU_CRASH_DUMP
#define configINCLUDE_FREERTOS_TASK_C_ADDITIONS_H 1 /* the scheduler's lists for a crash dump */
#endif
extern void task_time_switch_out(const void *task, volatile uint32_t *top);
#if defined(ECU_LOGGER_CONTAINED) && ECU_LOGGER_CONTAINED
/* This kernel port leaves out the stack check (configCHECK_FOR_STACK_OVERFLOW) of all tasks.
 * The same check here, but for the logger: its stack ends at a protected region. */
#define traceTASK_SWITCHED_OUT() do { \
    if(((pxCurrentTCB->xMPUSettings.ulTaskFlags & portTASK_IS_PRIVILEGED_FLAG) != 0u) && \
       ((pxCurrentTCB->pxStack[0] != 0xA5A5A5A5u) || (pxCurrentTCB->pxStack[1] != 0xA5A5A5A5u) || \
        (pxCurrentTCB->pxStack[2] != 0xA5A5A5A5u) || (pxCurrentTCB->pxStack[3] != 0xA5A5A5A5u))) \
        vApplicationStackOverflowHook((TaskHandle_t)pxCurrentTCB, pxCurrentTCB->pcTaskName); \
    task_time_switch_out((const void *)pxCurrentTCB, pxCurrentTCB->pxTopOfStack); } while(0)
#else
#define traceTASK_SWITCHED_OUT() \
    task_time_switch_out((const void *)pxCurrentTCB, pxCurrentTCB->pxTopOfStack)
#endif
#if defined(ECU_LOGGER_CONTAINED) && ECU_LOGGER_CONTAINED
/* The kernel port with memory protection, app/logging/logger_guard.h. Only the files that
 * run as the logger (LOGGER_KERNEL_CALLS, set by the build script) call the kernel through
 * its wrappers. All others call it directly, as in the normal build. */
#define configTOTAL_MPU_REGIONS                       8
#define configUSE_MPU_WRAPPERS_V1                     0
#define configENABLE_ACCESS_CONTROL_LIST              1
#define configPROTECTED_KERNEL_OBJECT_POOL_SIZE       8   /* 1 used: the logger itself */
#define configSYSTEM_CALL_STACK_SIZE                  128
#define configENFORCE_SYSTEM_CALLS_FROM_KERNEL_ONLY   1
#define configALLOW_UNPRIVILEGED_CRITICAL_SECTIONS    0
/* RAM and flash cached as without the regions; the kernel's default switches it off. */
#define configTEX_S_C_B_SRAM                          0x0BUL
#define configTEX_S_C_B_FLASH                         0x02UL
#ifndef LOGGER_KERNEL_CALLS
#define MPU_WRAPPERS_INCLUDED_FROM_API_FILE
#endif
#endif
/* shared/diag/timeline.h; the numbers are timeline_what_t. */
extern uint32_t timeline_task(const char *name);
extern void timeline_add(uint32_t what, uint32_t who, uint32_t more);
extern void timeline_irq_enter(void);
extern void timeline_irq_exit(void);
#define traceTASK_CREATE(tcb) ((tcb)->uxTaskNumber = timeline_task((tcb)->pcTaskName))
#define traceTASK_SWITCHED_IN() timeline_add(1u, pxCurrentTCB->uxTaskNumber, 0u)
#define traceMOVED_TASK_TO_READY_STATE(tcb) timeline_add(2u, (tcb)->uxTaskNumber, 0u)
#define traceISR_ENTER() timeline_irq_enter()
#define traceISR_EXIT() timeline_irq_exit()
#define traceISR_EXIT_TO_SCHEDULER() timeline_irq_exit()
/* USER CODE END Defines */

#endif /* FREERTOS_CONFIG_H */
