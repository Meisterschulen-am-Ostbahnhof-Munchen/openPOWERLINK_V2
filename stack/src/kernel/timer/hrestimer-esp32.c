/**
********************************************************************************
\file   kernel/timer/hrestimer-esp32.c

\brief  High-resolution timer module for ESP32 (GPTimer)

This module implements the high-resolution timers on ESP32 with ESP-IDF. Each of
the two timers is a GPTimer with 1 MHz resolution. The alarm interrupt runs from
IRAM (also while the flash cache is off) and wakes a high-priority task, which
calls the timer callback. This corresponds to the timer thread of the POSIX
implementation.

The application must enable CONFIG_GPTIMER_ISR_CACHE_SAFE.
\ingroup module_hrestimer
*******************************************************************************/

/*------------------------------------------------------------------------------
Copyright (c) 2016, B&R Industrial Automation GmbH
Copyright (c) 2026, HR Agrartechnik GmbH
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:
    * Redistributions of source code must retain the above copyright
      notice, this list of conditions and the following disclaimer.
    * Redistributions in binary form must reproduce the above copyright
      notice, this list of conditions and the following disclaimer in the
      documentation and/or other materials provided with the distribution.
    * Neither the name of the copyright holders nor the
      names of its contributors may be used to endorse or promote products
      derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL COPYRIGHT HOLDERS BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
------------------------------------------------------------------------------*/


//------------------------------------------------------------------------------
// includes
//------------------------------------------------------------------------------
#include <common/oplkinc.h>
#include <kernel/hrestimer.h>
#include <arch/esp32/target-esp32.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/gptimer.h"
#include "esp_attr.h"

//============================================================================//
//            P R I V A T E   D E F I N I T I O N S                           //
//============================================================================//

//------------------------------------------------------------------------------
// const defines
//------------------------------------------------------------------------------
#define TIMER_COUNT             2           ///< number of high-resolution timers
#define TIMER_MIN_VAL_SINGLE    20000       ///< minimum timer interval for single timeouts [ns]
#define TIMER_MIN_VAL_CYCLE     100000      ///< minimum timer interval for continuous timeouts [ns]
#define TIMER_RESOLUTION_HZ     1000000     ///< GPTimer resolution, 1 us

#define NOTIFY_EXIT             (1UL << 31) ///< task notification bit to stop the task

/* macros for timer handles */
#define TIMERHDL_MASK           0x0FFFFFFF
#define TIMERHDL_SHIFT          28
#define HDL_TO_IDX(hdl)         ((hdl >> TIMERHDL_SHIFT) - 1)
#define HDL_INIT(idx)           ((idx + 1) << TIMERHDL_SHIFT)
#define HDL_INC(hdl)            (((hdl + 1) & TIMERHDL_MASK) | (hdl & ~TIMERHDL_MASK))

//------------------------------------------------------------------------------
// local types
//------------------------------------------------------------------------------
/**
\brief High-resolution timer information structure
*/
typedef struct
{
    tTimerEventArg      eventArg;       ///< Event argument
    tTimerkCallback     pfnCallback;    ///< Pointer to timer callback function
    gptimer_handle_t    timer;          ///< GPTimer of this timer
    BOOL                fEnabled;       ///< GPTimer is enabled
    BOOL                fRunning;       ///< GPTimer is started
    volatile tTimerHdl  firedHandle;    ///< Handle at the time of the last alarm (set in the ISR)
} tHresTimerInfo;

/**
\brief High-resolution timer instance
*/
typedef struct
{
    tHresTimerInfo      aTimerInfo[TIMER_COUNT];    ///< Timer information
    TaskHandle_t        hTask;                      ///< Timer task
    SemaphoreHandle_t   mutex;                      ///< Serializes modify/delete
    volatile BOOL       fTaskExited;                ///< Set by the task when it exits
} tHresTimerInstance;

//------------------------------------------------------------------------------
// local vars
//------------------------------------------------------------------------------
static DRAM_ATTR tHresTimerInstance hresTimerInstance_l;

//------------------------------------------------------------------------------
// local function prototypes
//------------------------------------------------------------------------------
static bool timerIsr(gptimer_handle_t timer_p, const gptimer_alarm_event_data_t* pEdata_p, void* pUserCtx_p);
static void timerTask(void* pParm_p);

//============================================================================//
//            P U B L I C   F U N C T I O N S                                 //
//============================================================================//

//------------------------------------------------------------------------------
/**
\brief    Initialize high-resolution timer module

\return The function returns a tOplkError error code.

\ingroup module_hrestimer
*/
//------------------------------------------------------------------------------
tOplkError hrestimer_init(void)
{
    UINT                        index;
    tHresTimerInfo*             pTimerInfo;
    gptimer_config_t            timerConfig;
    gptimer_event_callbacks_t   callbacks;

    OPLK_MEMSET(&hresTimerInstance_l, 0, sizeof(hresTimerInstance_l));

    hresTimerInstance_l.mutex = xSemaphoreCreateMutex();
    if (hresTimerInstance_l.mutex == NULL)
        return kErrorNoResource;

    if (xTaskCreatePinnedToCore(timerTask, "oplk-hrtimer", CONFIG_ESP32_STACK_HRESTIMER, NULL,
                                CONFIG_ESP32_PRIO_HRESTIMER, &hresTimerInstance_l.hTask,
                                CONFIG_ESP32_KERNEL_CORE) != pdPASS)
    {
        vSemaphoreDelete(hresTimerInstance_l.mutex);
        hresTimerInstance_l.mutex = NULL;
        return kErrorNoResource;
    }

    OPLK_MEMSET(&timerConfig, 0, sizeof(timerConfig));
    timerConfig.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    timerConfig.direction = GPTIMER_COUNT_UP;
    timerConfig.resolution_hz = TIMER_RESOLUTION_HZ;

    OPLK_MEMSET(&callbacks, 0, sizeof(callbacks));
    callbacks.on_alarm = timerIsr;

    for (index = 0; index < TIMER_COUNT; index++)
    {
        pTimerInfo = &hresTimerInstance_l.aTimerInfo[index];

        /* With CONFIG_GPTIMER_ISR_CACHE_SAFE the user context must be in internal RAM:
         * pass the timer info (hresTimerInstance_l is DRAM_ATTR), not the index. */
        if ((gptimer_new_timer(&timerConfig, &pTimerInfo->timer) != ESP_OK) ||
            (gptimer_register_event_callbacks(pTimerInfo->timer, &callbacks, pTimerInfo) != ESP_OK) ||
            (gptimer_enable(pTimerInfo->timer) != ESP_OK))
        {
            DEBUG_LVL_ERROR_TRACE("%s() GPTimer %u could not be set up\n", __func__, index);
            hrestimer_exit();
            return kErrorNoResource;
        }
        pTimerInfo->fEnabled = TRUE;
    }

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief    Shut down high-resolution timer module

\return The function returns a tOplkError error code.

\ingroup module_hrestimer
*/
//------------------------------------------------------------------------------
tOplkError hrestimer_exit(void)
{
    UINT            index;
    UINT            wait = 0;
    tHresTimerInfo* pTimerInfo;

    for (index = 0; index < TIMER_COUNT; index++)
    {
        pTimerInfo = &hresTimerInstance_l.aTimerInfo[index];
        if (pTimerInfo->timer != NULL)
        {
            if (pTimerInfo->fRunning)
                gptimer_stop(pTimerInfo->timer);
            if (pTimerInfo->fEnabled)
                gptimer_disable(pTimerInfo->timer);
            gptimer_del_timer(pTimerInfo->timer);
            pTimerInfo->timer = NULL;
        }
        pTimerInfo->fEnabled = FALSE;
        pTimerInfo->fRunning = FALSE;
        pTimerInfo->eventArg.timerHdl.handle = 0;
        pTimerInfo->pfnCallback = NULL;
    }

    if (hresTimerInstance_l.hTask != NULL)
    {
        xTaskNotify(hresTimerInstance_l.hTask, NOTIFY_EXIT, eSetBits);
        while (!hresTimerInstance_l.fTaskExited && (wait++ < 100))
            vTaskDelay(pdMS_TO_TICKS(10));
        hresTimerInstance_l.hTask = NULL;
    }

    if (hresTimerInstance_l.mutex != NULL)
    {
        vSemaphoreDelete(hresTimerInstance_l.mutex);
        hresTimerInstance_l.mutex = NULL;
    }

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief    Modify a high-resolution timer

The function modifies the timeout of the timer with the specified handle.
If the handle to which the pointer points to is zero, the timer must be created
first. The callback receives the handle that was valid when the alarm fired, so
the caller can discard an alarm of the old timer.

\param[in,out]  pTimerHdl_p         Pointer to timer handle.
\param[in]      time_p              Relative timeout in [ns].
\param[in]      pfnCallback_p       Callback function, which is called when timer expires.
\param[in]      argument_p          User definable argument for timer.
\param[in]      fContinue_p         TRUE = periodic timer, FALSE = one-shot timer.

\return The function returns a tOplkError error code.

\ingroup module_hrestimer
*/
//------------------------------------------------------------------------------
tOplkError hrestimer_modifyTimer(tTimerHdl* pTimerHdl_p,
                                 ULONGLONG time_p,
                                 tTimerkCallback pfnCallback_p,
                                 ULONG argument_p,
                                 BOOL fContinue_p)
{
    tOplkError              ret = kErrorOk;
    UINT                    index;
    tHresTimerInfo*         pTimerInfo;
    gptimer_alarm_config_t  alarm;
    uint64_t                timeUs;

    if (pTimerHdl_p == NULL)
        return kErrorTimerInvalidHandle;

    xSemaphoreTake(hresTimerInstance_l.mutex, portMAX_DELAY);

    if (*pTimerHdl_p == 0)
    {   // no timer created yet -> search free timer info structure
        pTimerInfo = &hresTimerInstance_l.aTimerInfo[0];
        for (index = 0; index < TIMER_COUNT; index++, pTimerInfo++)
        {
            if (pTimerInfo->eventArg.timerHdl.handle == 0)
                break;
        }

        if (index >= TIMER_COUNT)
        {   // no free structure found
            ret = kErrorTimerNoTimerCreated;
            goto Exit;
        }

        pTimerInfo->eventArg.timerHdl.handle = HDL_INIT(index);
    }
    else
    {
        index = HDL_TO_IDX(*pTimerHdl_p);
        if (index >= TIMER_COUNT)
        {   // invalid handle
            ret = kErrorTimerInvalidHandle;
            goto Exit;
        }

        pTimerInfo = &hresTimerInstance_l.aTimerInfo[index];
    }

    // increase too small time values
    if (fContinue_p != FALSE)
    {
        if (time_p < TIMER_MIN_VAL_CYCLE)
            time_p = TIMER_MIN_VAL_CYCLE;
    }
    else
    {
        if (time_p < TIMER_MIN_VAL_SINGLE)
            time_p = TIMER_MIN_VAL_SINGLE;
    }

    if (pTimerInfo->fRunning)
    {
        gptimer_stop(pTimerInfo->timer);
        pTimerInfo->fRunning = FALSE;
    }

    /* increment timer handle
     * (if timer expires right after this statement, the user
     * would detect an unknown timer handle and discard it) */
    pTimerInfo->eventArg.timerHdl.handle = HDL_INC(pTimerInfo->eventArg.timerHdl.handle);
    *pTimerHdl_p = pTimerInfo->eventArg.timerHdl.handle;

    pTimerInfo->eventArg.argument.value = argument_p;
    pTimerInfo->pfnCallback = pfnCallback_p;

    timeUs = (time_p + 500ULL) / 1000ULL;

    OPLK_MEMSET(&alarm, 0, sizeof(alarm));
    alarm.alarm_count = timeUs;
    alarm.reload_count = 0;
    alarm.flags.auto_reload_on_alarm = (fContinue_p != FALSE);

    if ((gptimer_set_raw_count(pTimerInfo->timer, 0) != ESP_OK) ||
        (gptimer_set_alarm_action(pTimerInfo->timer, &alarm) != ESP_OK) ||
        (gptimer_start(pTimerInfo->timer) != ESP_OK))
    {
        DEBUG_LVL_ERROR_TRACE("%s() GPTimer %u could not be started\n", __func__, index);
        ret = kErrorTimerNoTimerCreated;
        goto Exit;
    }
    pTimerInfo->fRunning = TRUE;

Exit:
    xSemaphoreGive(hresTimerInstance_l.mutex);
    return ret;
}

//------------------------------------------------------------------------------
/**
\brief    Set an absolute timer

Not supported, edrvcyclic uses relative timers only.

\ingroup module_hrestimer
*/
//------------------------------------------------------------------------------
tOplkError hrestimer_setAbsoluteTimer(tTimerHdl* pTimerHdl_p,
                                      tTimestamp time_p,
                                      tTimerkCallback pfnCallback_p,
                                      ULONG argument_p)
{
    UNUSED_PARAMETER(pTimerHdl_p);
    UNUSED_PARAMETER(time_p);
    UNUSED_PARAMETER(pfnCallback_p);
    UNUSED_PARAMETER(argument_p);

    return kErrorTimerNoTimerCreated;
}

//------------------------------------------------------------------------------
/**
\brief    Delete a high-resolution timer

\param[in,out]  pTimerHdl_p         Pointer to timer handle, reset to zero.

\return The function returns a tOplkError error code.

\ingroup module_hrestimer
*/
//------------------------------------------------------------------------------
tOplkError hrestimer_deleteTimer(tTimerHdl* pTimerHdl_p)
{
    tOplkError      ret = kErrorOk;
    UINT            index;
    tHresTimerInfo* pTimerInfo;

    if (pTimerHdl_p == NULL)
        return kErrorTimerInvalidHandle;

    if (*pTimerHdl_p == 0)
    {   // no timer created yet
        return ret;
    }

    index = HDL_TO_IDX(*pTimerHdl_p);
    if (index >= TIMER_COUNT)
    {   // invalid handle
        return kErrorTimerInvalidHandle;
    }

    xSemaphoreTake(hresTimerInstance_l.mutex, portMAX_DELAY);

    pTimerInfo = &hresTimerInstance_l.aTimerInfo[index];
    if (pTimerInfo->eventArg.timerHdl.handle == *pTimerHdl_p)
    {
        if (pTimerInfo->fRunning)
        {
            gptimer_stop(pTimerInfo->timer);
            pTimerInfo->fRunning = FALSE;
        }
        pTimerInfo->eventArg.timerHdl.handle = 0;
        pTimerInfo->pfnCallback = NULL;
    }
    *pTimerHdl_p = 0;

    xSemaphoreGive(hresTimerInstance_l.mutex);

    return ret;
}

//------------------------------------------------------------------------------
/**
\brief    Control external synchronization interrupt

Not supported, the call is ignored.

\ingroup module_hrestimer
*/
//------------------------------------------------------------------------------
void hrestimer_controlExtSyncIrq(BOOL fEnable_p)
{
    UNUSED_PARAMETER(fEnable_p);
}

//------------------------------------------------------------------------------
/**
\brief    Set external synchronization interrupt time

Not supported, the call is ignored.

\ingroup module_hrestimer
*/
//------------------------------------------------------------------------------
void hrestimer_setExtSyncIrqTime(tTimestamp time_p)
{
    UNUSED_PARAMETER(time_p);
}

//============================================================================//
//            P R I V A T E   F U N C T I O N S                               //
//============================================================================//
/// \name Private Functions
/// \{

//------------------------------------------------------------------------------
/**
\brief    GPTimer alarm interrupt

Runs from IRAM. Notes the current handle and wakes the timer task.

\return TRUE if a higher priority task was woken.
*/
//------------------------------------------------------------------------------
static bool IRAM_ATTR timerIsr(gptimer_handle_t timer_p,
                               const gptimer_alarm_event_data_t* pEdata_p,
                               void* pUserCtx_p)
{
    tHresTimerInfo* pTimerInfo = (tHresTimerInfo*)pUserCtx_p;
    UINT            index = (UINT)(pTimerInfo - &hresTimerInstance_l.aTimerInfo[0]);
    BaseType_t      fWoken = pdFALSE;

    (void)timer_p;
    (void)pEdata_p;

    pTimerInfo->firedHandle = pTimerInfo->eventArg.timerHdl.handle;
    xTaskNotifyFromISR(hresTimerInstance_l.hTask, (1UL << index), eSetBits, &fWoken);

    return (fWoken == pdTRUE);
}

//------------------------------------------------------------------------------
/**
\brief    Timer task

Calls the callbacks of the expired timers.

\param[in]      pParm_p             Not used.
*/
//------------------------------------------------------------------------------
static void timerTask(void* pParm_p)
{
    uint32_t        bits;
    UINT            index;
    tHresTimerInfo* pTimerInfo;
    tTimerEventArg  eventArg;
    tTimerkCallback pfnCallback;

    UNUSED_PARAMETER(pParm_p);

    for (;;)
    {
        bits = 0;
        xTaskNotifyWait(0, 0xFFFFFFFFUL, &bits, portMAX_DELAY);

        if (bits & NOTIFY_EXIT)
            break;

        for (index = 0; index < TIMER_COUNT; index++)
        {
            if ((bits & (1UL << index)) == 0)
                continue;

            pTimerInfo = &hresTimerInstance_l.aTimerInfo[index];
            pfnCallback = pTimerInfo->pfnCallback;
            eventArg = pTimerInfo->eventArg;
            eventArg.timerHdl.handle = pTimerInfo->firedHandle;

            if (pfnCallback != NULL)
                pfnCallback(&eventArg);
        }
    }

    hresTimerInstance_l.fTaskExited = TRUE;
    vTaskDelete(NULL);
}

/// \}
