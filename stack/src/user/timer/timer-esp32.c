/**
********************************************************************************
\file   user/timer/timer-esp32.c

\brief  User timer module using the ESP-IDF esp_timer

This file contains the user timer module for ESP-IDF. Every openPOWERLINK timer
is an esp_timer one-shot timer; on expiry the callback (esp_timer task) posts a
timer event, as the Linux implementation does from its timer thread.

The timers come from a fixed pool and are never freed, so a callback that is
already running while its timer is deleted never touches freed memory.
\ingroup module_timeru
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
#include <user/timeru.h>
#include <user/eventu.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"

//============================================================================//
//            P R I V A T E   D E F I N I T I O N S                           //
//============================================================================//

//------------------------------------------------------------------------------
// const defines
//------------------------------------------------------------------------------
#ifndef CONFIG_ESP32_TIMERU_COUNT
#define CONFIG_ESP32_TIMERU_COUNT   128     ///< Number of user timers that may run at the same time
#endif

//------------------------------------------------------------------------------
// local types
//------------------------------------------------------------------------------
typedef struct
{
    esp_timer_handle_t  timer;          ///< esp_timer, created on first use and kept
    tTimerArg           timerArgument;  ///< Argument of the current timer
    BOOL                fInUse;         ///< Entry belongs to a timer handle
} tTimeruData;

typedef struct
{
    SemaphoreHandle_t   mutex;          ///< Protects the pool and serializes callbacks with modify/delete
    tTimeruData         aTimer[CONFIG_ESP32_TIMERU_COUNT];
} tTimeruInstance;

//------------------------------------------------------------------------------
// local vars
//------------------------------------------------------------------------------
static tTimeruInstance timeruInstance_l;

//------------------------------------------------------------------------------
// local function prototypes
//------------------------------------------------------------------------------
static void cbTimer(void* pArg_p);

//============================================================================//
//            P U B L I C   F U N C T I O N S                                 //
//============================================================================//

//------------------------------------------------------------------------------
/**
\brief  Initialize user timers

\return The function returns a tOplkError error code.

\ingroup module_timeru
*/
//------------------------------------------------------------------------------
tOplkError timeru_init(void)
{
    if (timeruInstance_l.mutex == NULL)
    {
        timeruInstance_l.mutex = xSemaphoreCreateMutex();
        if (timeruInstance_l.mutex == NULL)
            return kErrorNoResource;
    }

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Shut down user timers

All timers are stopped and released. The esp_timers stay for the next
initialization.

\return The function returns a tOplkError error code.

\ingroup module_timeru
*/
//------------------------------------------------------------------------------
tOplkError timeru_exit(void)
{
    UINT    i;

    if (timeruInstance_l.mutex == NULL)
        return kErrorOk;

    xSemaphoreTake(timeruInstance_l.mutex, portMAX_DELAY);
    for (i = 0; i < CONFIG_ESP32_TIMERU_COUNT; i++)
    {
        if (timeruInstance_l.aTimer[i].timer != NULL)
            esp_timer_stop(timeruInstance_l.aTimer[i].timer);
        timeruInstance_l.aTimer[i].fInUse = FALSE;
    }
    xSemaphoreGive(timeruInstance_l.mutex);

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  User timer process function

Nothing to do, the esp_timer task calls the timer callbacks.

\return The function returns a tOplkError error code.

\ingroup module_timeru
*/
//------------------------------------------------------------------------------
tOplkError timeru_process(void)
{
    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Create and start a new timer

\param[out]     pTimerHdl_p         Pointer to store the timer handle.
\param[in]      timeInMs_p          Timeout in milliseconds.
\param[in]      pArgument_p         Pointer to the timer argument.

\return The function returns a tOplkError error code.

\ingroup module_timeru
*/
//------------------------------------------------------------------------------
tOplkError timeru_setTimer(tTimerHdl* pTimerHdl_p,
                           ULONG timeInMs_p,
                           const tTimerArg* pArgument_p)
{
    tTimeruData*    pData = NULL;
    tOplkError      ret = kErrorOk;
    UINT            i;

    if ((pTimerHdl_p == NULL) || (pArgument_p == NULL))
        return kErrorTimerInvalidHandle;

    xSemaphoreTake(timeruInstance_l.mutex, portMAX_DELAY);

    for (i = 0; i < CONFIG_ESP32_TIMERU_COUNT; i++)
    {
        if (!timeruInstance_l.aTimer[i].fInUse)
        {
            pData = &timeruInstance_l.aTimer[i];
            break;
        }
    }

    if (pData == NULL)
    {
        DEBUG_LVL_ERROR_TRACE("%s() No free timer (CONFIG_ESP32_TIMERU_COUNT %d)!\n",
                              __func__, CONFIG_ESP32_TIMERU_COUNT);
        ret = kErrorTimerNoTimerCreated;
        goto Exit;
    }

    if (pData->timer == NULL)
    {
        esp_timer_create_args_t args;

        OPLK_MEMSET(&args, 0, sizeof(args));
        args.callback = cbTimer;
        args.arg = pData;
        args.dispatch_method = ESP_TIMER_TASK;
        args.name = "oplk-timeru";
        if (esp_timer_create(&args, &pData->timer) != ESP_OK)
        {
            DEBUG_LVL_ERROR_TRACE("%s() Error creating timer!\n", __func__);
            pData->timer = NULL;
            ret = kErrorNoResource;
            goto Exit;
        }
    }

    OPLK_MEMCPY(&pData->timerArgument, pArgument_p, sizeof(tTimerArg));
    if (esp_timer_start_once(pData->timer, (uint64_t)timeInMs_p * 1000ULL) != ESP_OK)
    {
        DEBUG_LVL_ERROR_TRACE("%s() Error starting timer!\n", __func__);
        ret = kErrorTimerNoTimerCreated;
        goto Exit;
    }

    pData->fInUse = TRUE;
    *pTimerHdl_p = (tTimerHdl)pData;

Exit:
    xSemaphoreGive(timeruInstance_l.mutex);
    return ret;
}

//------------------------------------------------------------------------------
/**
\brief  Modify a timer

If the timer was not yet created, it is created.

\param[in,out]  pTimerHdl_p         Pointer to the timer handle.
\param[in]      timeInMs_p          Timeout in milliseconds.
\param[in]      pArgument_p         Pointer to the timer argument.

\return The function returns a tOplkError error code.

\ingroup module_timeru
*/
//------------------------------------------------------------------------------
tOplkError timeru_modifyTimer(tTimerHdl* pTimerHdl_p,
                              ULONG timeInMs_p,
                              const tTimerArg* pArgument_p)
{
    tTimeruData*    pData;
    tOplkError      ret = kErrorOk;

    if ((pTimerHdl_p == NULL) || (pArgument_p == NULL))
        return kErrorTimerInvalidHandle;

    if (*pTimerHdl_p == 0)
        return timeru_setTimer(pTimerHdl_p, timeInMs_p, pArgument_p);

    pData = (tTimeruData*)*pTimerHdl_p;

    xSemaphoreTake(timeruInstance_l.mutex, portMAX_DELAY);
    esp_timer_stop(pData->timer);   // ESP_ERR_INVALID_STATE if not running, that is fine
    OPLK_MEMCPY(&pData->timerArgument, pArgument_p, sizeof(tTimerArg));
    if (esp_timer_start_once(pData->timer, (uint64_t)timeInMs_p * 1000ULL) != ESP_OK)
    {
        DEBUG_LVL_ERROR_TRACE("%s() Error starting timer!\n", __func__);
        ret = kErrorTimerNoTimerCreated;
    }
    xSemaphoreGive(timeruInstance_l.mutex);

    return ret;
}

//------------------------------------------------------------------------------
/**
\brief  Delete a timer

\param[in,out]  pTimerHdl_p         Pointer to the timer handle, reset to 0.

\return The function returns a tOplkError error code.

\ingroup module_timeru
*/
//------------------------------------------------------------------------------
tOplkError timeru_deleteTimer(tTimerHdl* pTimerHdl_p)
{
    tTimeruData*    pData;

    if (pTimerHdl_p == NULL)
        return kErrorTimerInvalidHandle;

    if (*pTimerHdl_p == 0)
        return kErrorOk;

    pData = (tTimeruData*)*pTimerHdl_p;

    xSemaphoreTake(timeruInstance_l.mutex, portMAX_DELAY);
    esp_timer_stop(pData->timer);
    pData->fInUse = FALSE;
    xSemaphoreGive(timeruInstance_l.mutex);

    *pTimerHdl_p = 0;

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Check if a timer is running

\param[in]      timerHdl_p          Timer handle.

\return TRUE if the timer is running.

\ingroup module_timeru
*/
//------------------------------------------------------------------------------
BOOL timeru_isActive(tTimerHdl timerHdl_p)
{
    const tTimeruData*  pData;

    if (timerHdl_p == 0)
        return FALSE;

    pData = (const tTimeruData*)timerHdl_p;

    return (pData->fInUse && esp_timer_is_active(pData->timer)) ? TRUE : FALSE;
}

//============================================================================//
//            P R I V A T E   F U N C T I O N S                               //
//============================================================================//
/// \name Private Functions
/// \{

//------------------------------------------------------------------------------
/**
\brief  Timer callback

Runs in the esp_timer task and posts the timer event. A timer that was deleted
in the meantime is ignored.

\param[in]      pArg_p              Pointer to the timer data.
*/
//------------------------------------------------------------------------------
static void cbTimer(void* pArg_p)
{
    const tTimeruData*  pData = (const tTimeruData*)pArg_p;
    tEvent              event;
    tTimerEventArg      timerEventArg;
    BOOL                fPost;

    xSemaphoreTake(timeruInstance_l.mutex, portMAX_DELAY);
    fPost = pData->fInUse;
    if (fPost)
    {
        timerEventArg.timerHdl.handle = (tTimerHdl)pData;
        OPLK_MEMCPY(&timerEventArg.argument,
                    &pData->timerArgument.argument,
                    sizeof(timerEventArg.argument));

        event.eventSink = pData->timerArgument.eventSink;
        event.eventType = kEventTypeTimer;
        OPLK_MEMSET(&event.netTime, 0x00, sizeof(tNetTime));
        event.eventArg.pEventArg = &timerEventArg;
        event.eventArgSize = sizeof(timerEventArg);
    }
    xSemaphoreGive(timeruInstance_l.mutex);

    if (fPost)
        eventu_postEvent(&event);
}

/// \}
