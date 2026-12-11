/**
********************************************************************************
\file   esp32/target-esp32.c

\brief  Target specific functions for ESP32 (ESP-IDF/FreeRTOS)

The file implements target specific functions used in the openPOWERLINK stack:
sleep, tick count, time stamp, mutexes and the event semaphores shared by
kernel and user part.
\ingroup module_target
*******************************************************************************/

/*------------------------------------------------------------------------------
Copyright (c) 2016, B&R Industrial Automation GmbH
Copyright (c) 2018, Kalycito Infotech Private Limited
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
#include <common/target.h>
#include <arch/esp32/target-esp32.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_mac.h"
#include "esp_timer.h"

//============================================================================//
//            P R I V A T E   D E F I N I T I O N S                           //
//============================================================================//

//------------------------------------------------------------------------------
// const defines
//------------------------------------------------------------------------------
#define EVENT_SEM_MAX_COUNT     1024

//------------------------------------------------------------------------------
// local vars
//------------------------------------------------------------------------------
static SemaphoreHandle_t    aEventSem_l[kTargetEsp32EventSemCount];
static portMUX_TYPE         eventSemLock_l = portMUX_INITIALIZER_UNLOCKED;

//============================================================================//
//            P U B L I C   F U N C T I O N S                                 //
//============================================================================//

//------------------------------------------------------------------------------
/**
\brief  Initialize target specific stuff

\return The function returns a tOplkError error code.
*/
//------------------------------------------------------------------------------
tOplkError target_init(void)
{
    UINT    i;

    for (i = 0; i < kTargetEsp32EventSemCount; i++)
    {
        if (target_esp32_getEventSem((eTargetEsp32EventSem)i) == NULL)
            return kErrorNoResource;
    }

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Clean up target specific stuff

The event semaphores stay allocated, a following target_init() reuses them.

\return The function returns a tOplkError error code.
*/
//------------------------------------------------------------------------------
tOplkError target_cleanup(void)
{
    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief Sleep for the specified number of milliseconds

\param[in]      milliSeconds_p      Number of milliseconds to sleep

\ingroup module_target
*/
//------------------------------------------------------------------------------
void target_msleep(UINT32 milliSeconds_p)
{
    TickType_t  ticks = pdMS_TO_TICKS(milliSeconds_p);

    vTaskDelay((ticks == 0) ? 1 : ticks);
}

//------------------------------------------------------------------------------
/**
\brief  Set IP address of the virtual Ethernet interface

Virtual Ethernet is not supported on this target.

\ingroup module_target
*/
//------------------------------------------------------------------------------
tOplkError target_setIpAdrs(const char* ifName_p,
                            UINT32 ipAddress_p,
                            UINT32 subnetMask_p,
                            UINT16 mtu_p)
{
    UNUSED_PARAMETER(ifName_p);
    UNUSED_PARAMETER(ipAddress_p);
    UNUSED_PARAMETER(subnetMask_p);
    UNUSED_PARAMETER(mtu_p);

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Set default gateway of the virtual Ethernet interface

Virtual Ethernet is not supported on this target.

\ingroup module_target
*/
//------------------------------------------------------------------------------
tOplkError target_setDefaultGateway(UINT32 defaultGateway_p)
{
    UNUSED_PARAMETER(defaultGateway_p);

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Enables global interrupt

As in the Linux port the kernel modules run in tasks and use own locks, so
nothing is to be done here.

\ingroup module_target
*/
//------------------------------------------------------------------------------
void target_enableGlobalInterrupt(BOOL fEnable_p)
{
    UNUSED_PARAMETER(fEnable_p);
}

//------------------------------------------------------------------------------
/**
\brief  Set interrupt context flag

\ingroup module_target
*/
//------------------------------------------------------------------------------
void target_setInterruptContextFlag(BOOL fEnable_p)
{
    UNUSED_PARAMETER(fEnable_p);
}

//------------------------------------------------------------------------------
/**
\brief  Get interrupt context flag

\return The function returns the state of the interrupt context flag.

\ingroup module_target
*/
//------------------------------------------------------------------------------
BOOL target_getInterruptContextFlag(void)
{
    return FALSE;
}

//------------------------------------------------------------------------------
/**
\brief  Get tick count

\return Returns the system tick in milliseconds

\ingroup module_target
*/
//------------------------------------------------------------------------------
UINT32 target_getTickCount(void)
{
    return (UINT32)(esp_timer_get_time() / 1000);
}

//------------------------------------------------------------------------------
/**
\brief  Get current timestamp

\return The function returns the timestamp in nanoseconds
*/
//------------------------------------------------------------------------------
ULONGLONG target_getCurrentTimestamp(void)
{
    return (ULONGLONG)esp_timer_get_time() * 1000ULL;
}

//------------------------------------------------------------------------------
/**
\brief  Set POWERLINK status/error LED

The board has no POWERLINK LEDs, the call is ignored.

\ingroup module_target
*/
//------------------------------------------------------------------------------
tOplkError target_setLed(tLedType ledType_p, BOOL fLedOn_p)
{
    UNUSED_PARAMETER(ledType_p);
    UNUSED_PARAMETER(fLedOn_p);

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Enumerate network interfaces

There is exactly one interface: the internal EMAC.

\param[out]     pInterfaces_p       Pointer to the interface list.
\param[in,out]  pNoInterfaces_p     In: size of the list, out: number of interfaces.

\return The function returns a tOplkError error code.

\ingroup module_target
*/
//------------------------------------------------------------------------------
tOplkError target_enumerateNetworkInterfaces(tNetIfId* pInterfaces_p,
                                             size_t* pNoInterfaces_p)
{
    if ((pInterfaces_p == NULL) || (pNoInterfaces_p == NULL))
        return kErrorInvalidOperation;

    if (*pNoInterfaces_p >= 1)
    {
        OPLK_MEMSET(&pInterfaces_p[0], 0, sizeof(tNetIfId));
        esp_read_mac(pInterfaces_p[0].aMacAddress, ESP_MAC_ETH);
        strncpy(pInterfaces_p[0].aDeviceName, "emac0", sizeof(pInterfaces_p[0].aDeviceName) - 1);
        strncpy(pInterfaces_p[0].aDeviceDescription, "ESP32 internal EMAC",
                sizeof(pInterfaces_p[0].aDeviceDescription) - 1);
    }
    *pNoInterfaces_p = 1;

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Create mutex

The mutex is a binary semaphore as in the Linux port, so it may be released by
another task than the one that took it.

\param[in]      mutexName_p         Not used.
\param[out]     pMutex_p            Pointer to the mutex handle.

\return The function returns a tOplkError error code.

\ingroup module_target
*/
//------------------------------------------------------------------------------
tOplkError target_createMutex(const char* mutexName_p,
                              OPLK_MUTEX_T* pMutex_p)
{
    SemaphoreHandle_t   sem;

    UNUSED_PARAMETER(mutexName_p);

    sem = xSemaphoreCreateBinary();
    if (sem == NULL)
        return kErrorNoFreeInstance;

    xSemaphoreGive(sem);
    *pMutex_p = (OPLK_MUTEX_T)sem;

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Destroy mutex

\param[in]      mutexId_p           Mutex handle.

\ingroup module_target
*/
//------------------------------------------------------------------------------
void target_destroyMutex(OPLK_MUTEX_T mutexId_p)
{
    if (mutexId_p != NULL)
        vSemaphoreDelete((SemaphoreHandle_t)mutexId_p);
}

//------------------------------------------------------------------------------
/**
\brief  Lock mutex

\param[in]      mutexId_p           Mutex handle.

\return The function returns a tOplkError error code.

\ingroup module_target
*/
//------------------------------------------------------------------------------
tOplkError target_lockMutex(OPLK_MUTEX_T mutexId_p)
{
    if ((mutexId_p == NULL) ||
        (xSemaphoreTake((SemaphoreHandle_t)mutexId_p, portMAX_DELAY) != pdTRUE))
        return kErrorIllegalInstance;

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Unlock mutex

\param[in]      mutexId_p           Mutex handle.

\ingroup module_target
*/
//------------------------------------------------------------------------------
void target_unlockMutex(OPLK_MUTEX_T mutexId_p)
{
    if (mutexId_p != NULL)
        xSemaphoreGive((SemaphoreHandle_t)mutexId_p);
}

//------------------------------------------------------------------------------
/**
\brief  Get a shared event semaphore

The semaphore is created on first use.

\param[in]      sem_p               Selects the semaphore.

\return The semaphore handle or NULL.
*/
//------------------------------------------------------------------------------
void* target_esp32_getEventSem(eTargetEsp32EventSem sem_p)
{
    SemaphoreHandle_t   sem;

    if (sem_p >= kTargetEsp32EventSemCount)
        return NULL;

    sem = aEventSem_l[sem_p];
    if (sem == NULL)
    {
        SemaphoreHandle_t newSem = xSemaphoreCreateCounting(EVENT_SEM_MAX_COUNT, 0);

        if (newSem == NULL)
            return NULL;

        taskENTER_CRITICAL(&eventSemLock_l);
        if (aEventSem_l[sem_p] == NULL)
        {
            aEventSem_l[sem_p] = newSem;
            newSem = NULL;
        }
        sem = aEventSem_l[sem_p];
        taskEXIT_CRITICAL(&eventSemLock_l);

        if (newSem != NULL)
            vSemaphoreDelete(newSem);
    }

    return sem;
}

//------------------------------------------------------------------------------
/**
\brief  Post a shared event semaphore

\param[in]      sem_p               Selects the semaphore.
*/
//------------------------------------------------------------------------------
void target_esp32_postEventSem(eTargetEsp32EventSem sem_p)
{
    SemaphoreHandle_t   sem = (SemaphoreHandle_t)target_esp32_getEventSem(sem_p);

    if (sem != NULL)
        xSemaphoreGive(sem);
}

//------------------------------------------------------------------------------
/**
\brief  Wait for a shared event semaphore

\param[in]      sem_p               Selects the semaphore.
\param[in]      timeoutMs_p         Timeout in milliseconds.

\return TRUE if the semaphore was taken, FALSE on timeout.
*/
//------------------------------------------------------------------------------
BOOL target_esp32_waitEventSem(eTargetEsp32EventSem sem_p, UINT32 timeoutMs_p)
{
    SemaphoreHandle_t   sem = (SemaphoreHandle_t)target_esp32_getEventSem(sem_p);

    if (sem == NULL)
        return FALSE;

    return (xSemaphoreTake(sem, pdMS_TO_TICKS(timeoutMs_p)) == pdTRUE) ? TRUE : FALSE;
}
