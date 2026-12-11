/**
********************************************************************************
\file   user/event/eventucal-freertos.c

\brief  User event CAL module for FreeRTOS

This file implements the user event CAL module for FreeRTOS. As in the Linux
port, the events are passed through circular buffers and processed by an own
task. The semaphores are shared with the kernel part through the target module.
\ingroup module_eventucal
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
#include <user/eventucal.h>
#include <user/eventucalintf.h>
#include <common/target.h>
#include <arch/esp32/target-esp32.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

//============================================================================//
//            P R I V A T E   D E F I N I T I O N S                           //
//============================================================================//

//------------------------------------------------------------------------------
// const defines
//------------------------------------------------------------------------------
#define EVENT_WAIT_TIMEOUT_MS       50

//------------------------------------------------------------------------------
// local types
//------------------------------------------------------------------------------
typedef struct
{
    TaskHandle_t            hTask;
    volatile BOOL           fStopThread;
    BOOL                    fInitialized;
} tEventCalInstance;

//------------------------------------------------------------------------------
// local vars
//------------------------------------------------------------------------------
static tEventCalInstance    instance_l;

//------------------------------------------------------------------------------
// local function prototypes
//------------------------------------------------------------------------------
static void eventTask(void* pArg_p);
static void signalKernelEvent(void);
static void signalUserEvent(void);

//============================================================================//
//            P U B L I C   F U N C T I O N S                                 //
//============================================================================//

//------------------------------------------------------------------------------
/**
\brief    Initialize user event CAL module

\return The function returns a tOplkError error code.

\ingroup module_eventucal
*/
//------------------------------------------------------------------------------
tOplkError eventucal_init(void)
{
    OPLK_MEMSET(&instance_l, 0, sizeof(tEventCalInstance));

    if ((target_esp32_getEventSem(kTargetEsp32EventSemUser) == NULL) ||
        (target_esp32_getEventSem(kTargetEsp32EventSemKernel) == NULL))
        goto Exit;

    if (eventucal_initQueueCircbuf(kEventQueueK2U) != kErrorOk)
        goto Exit;

    if (eventucal_initQueueCircbuf(kEventQueueU2K) != kErrorOk)
        goto Exit;

    if (eventucal_initQueueCircbuf(kEventQueueUInt) != kErrorOk)
        goto Exit;

    eventucal_setSignalingCircbuf(kEventQueueU2K, signalKernelEvent);
    eventucal_setSignalingCircbuf(kEventQueueUInt, signalUserEvent);

    instance_l.fStopThread = FALSE;
    if (xTaskCreatePinnedToCore(eventTask, "oplk-eventu", CONFIG_ESP32_STACK_EVENTU, &instance_l,
                                CONFIG_ESP32_PRIO_EVENTU, &instance_l.hTask, tskNO_AFFINITY) != pdPASS)
        goto Exit;

    instance_l.fInitialized = TRUE;
    return kErrorOk;

Exit:
    eventucal_exitQueueCircbuf(kEventQueueK2U);
    eventucal_exitQueueCircbuf(kEventQueueU2K);
    eventucal_exitQueueCircbuf(kEventQueueUInt);

    return kErrorNoResource;
}

//------------------------------------------------------------------------------
/**
\brief    Clean up user event CAL module

\return The function returns a tOplkError error code.

\ingroup module_eventucal
*/
//------------------------------------------------------------------------------
tOplkError eventucal_exit(void)
{
    UINT    i = 0;

    if (instance_l.fInitialized != FALSE)
    {
        instance_l.fStopThread = TRUE;
        while (instance_l.fStopThread != FALSE)
        {
            target_msleep(10);
            if (i++ > 100)
            {
                DEBUG_LVL_ERROR_TRACE("%s() Event task is not terminating, continue shutdown...!\n", __func__);
                break;
            }
        }

        eventucal_exitQueueCircbuf(kEventQueueK2U);
        eventucal_exitQueueCircbuf(kEventQueueU2K);
        eventucal_exitQueueCircbuf(kEventQueueUInt);
    }

    instance_l.fInitialized = FALSE;

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief    Post kernel event

\param[in]      pEvent_p            Event to be posted.

\return The function returns a tOplkError error code.

\ingroup module_eventucal
*/
//------------------------------------------------------------------------------
tOplkError eventucal_postKernelEvent(const tEvent* pEvent_p)
{
    // Check parameter validity
    ASSERT(pEvent_p != NULL);

    return eventucal_postEventCircbuf(kEventQueueU2K, pEvent_p);
}

//------------------------------------------------------------------------------
/**
\brief    Post user event

\param[in]      pEvent_p            Event to be posted.

\return The function returns a tOplkError error code.

\ingroup module_eventucal
*/
//------------------------------------------------------------------------------
tOplkError eventucal_postUserEvent(const tEvent* pEvent_p)
{
    // Check parameter validity
    ASSERT(pEvent_p != NULL);

    return eventucal_postEventCircbuf(kEventQueueUInt, pEvent_p);
}

//------------------------------------------------------------------------------
/**
\brief    Process function of user event CAL

Nothing to do, the events are processed by an own task.

\ingroup module_eventucal
*/
//------------------------------------------------------------------------------
void eventucal_process(void)
{
}

//============================================================================//
//            P R I V A T E   F U N C T I O N S                               //
//============================================================================//
/// \name Private Functions
/// \{

//------------------------------------------------------------------------------
/**
\brief    Event handler task

\param[in]      pArg_p              Pointer to the instance.
*/
//------------------------------------------------------------------------------
static void eventTask(void* pArg_p)
{
    tEventCalInstance*  pInstance = (tEventCalInstance*)pArg_p;

    while (!pInstance->fStopThread)
    {
        if (target_esp32_waitEventSem(kTargetEsp32EventSemUser, EVENT_WAIT_TIMEOUT_MS))
        {
            /* first handle all kernel to user events --> higher priority! */
            if (eventucal_getEventCountCircbuf(kEventQueueK2U) > 0)
            {
                eventucal_processEventCircbuf(kEventQueueK2U);
            }
            else
            {
                if (eventucal_getEventCountCircbuf(kEventQueueUInt) > 0)
                {
                    eventucal_processEventCircbuf(kEventQueueUInt);
                }
            }
        }
    }

    pInstance->fStopThread = FALSE;
    vTaskDelete(NULL);
}

//------------------------------------------------------------------------------
/**
\brief    Signal a user event
*/
//------------------------------------------------------------------------------
static void signalUserEvent(void)
{
    target_esp32_postEventSem(kTargetEsp32EventSemUser);
}

//------------------------------------------------------------------------------
/**
\brief    Signal a kernel event
*/
//------------------------------------------------------------------------------
static void signalKernelEvent(void)
{
    target_esp32_postEventSem(kTargetEsp32EventSemKernel);
}

/// \}
