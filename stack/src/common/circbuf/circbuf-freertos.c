/**
********************************************************************************
\file   circbuf/circbuf-freertos.c

\brief  Architecture specific circular buffer functions for FreeRTOS

The file implements the architecture specific functions of the circular buffer
library for FreeRTOS. Kernel and user part run in one image, so the instances
are kept in a static table (as in the no-OS variant) and every buffer is
protected by its own FreeRTOS mutex.
\ingroup module_lib_circbuf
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
#include "circbuf-arch.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

//============================================================================//
//            P R I V A T E   D E F I N I T I O N S                           //
//============================================================================//

//------------------------------------------------------------------------------
// local vars
//------------------------------------------------------------------------------
static tCircBufInstance     instance_l[NR_OF_CIRC_BUFFERS];
static SemaphoreHandle_t    aLock_l[NR_OF_CIRC_BUFFERS];
static portMUX_TYPE         createLock_l = portMUX_INITIALIZER_UNLOCKED;

//============================================================================//
//            P U B L I C   F U N C T I O N S                                 //
//============================================================================//

//------------------------------------------------------------------------------
/**
\brief  Create circular buffer instance

Kernel and user part get the same instance for the same ID.

\param[in]      id_p                ID of the circular buffer.
\param[in]      fNew_p              Not used.

\return The function returns the pointer to the buffer instance or NULL.

\ingroup module_lib_circbuf
*/
//------------------------------------------------------------------------------
tCircBufInstance* circbuf_createInstance(UINT8 id_p, BOOL fNew_p)
{
    tCircBufInstance*   pInstance;

    UNUSED_PARAMETER(fNew_p);

    if (id_p >= NR_OF_CIRC_BUFFERS)
        return NULL;

    if (aLock_l[id_p] == NULL)
    {
        SemaphoreHandle_t lock = xSemaphoreCreateMutex();

        if (lock == NULL)
        {
            DEBUG_LVL_ERROR_TRACE("%s() creating mutex failed!\n", __func__);
            return NULL;
        }

        taskENTER_CRITICAL(&createLock_l);
        if (aLock_l[id_p] == NULL)
        {
            aLock_l[id_p] = lock;
            lock = NULL;
        }
        taskEXIT_CRITICAL(&createLock_l);

        if (lock != NULL)
            vSemaphoreDelete(lock);
    }

    pInstance = &instance_l[id_p];
    pInstance->pCircBufArchInstance = aLock_l[id_p];
    pInstance->bufferId = id_p;

    return pInstance;
}

//------------------------------------------------------------------------------
/**
\brief  Free circular buffer instance

The instance and its mutex stay in the static table.

\param[in]      pInstance_p         Pointer to the circular buffer instance.

\ingroup module_lib_circbuf
*/
//------------------------------------------------------------------------------
void circbuf_freeInstance(tCircBufInstance* pInstance_p)
{
    UNUSED_PARAMETER(pInstance_p);
}

//------------------------------------------------------------------------------
/**
\brief  Allocate circular buffer

\param[in]      pInstance_p         Pointer to the circular buffer instance.
\param[in,out]  pSize_p             Size of the buffer.

\return The function returns a tCircBufError error code.

\ingroup module_lib_circbuf
*/
//------------------------------------------------------------------------------
tCircBufError circbuf_allocBuffer(tCircBufInstance* pInstance_p, size_t* pSize_p)
{
    size_t  size;

    // Check parameter validity
    ASSERT(pInstance_p != NULL);
    ASSERT(pSize_p != NULL);

    size = *pSize_p + sizeof(tCircBufHeader);
    pInstance_p->pCircBufHeader = (tCircBufHeader*)OPLK_MALLOC(size);
    if (pInstance_p->pCircBufHeader == NULL)
    {
        DEBUG_LVL_ERROR_TRACE("%s() malloc failed!\n", __func__);
        return kCircBufNoResource;
    }

    pInstance_p->pCircBuf = ((UINT8*)pInstance_p->pCircBufHeader) + sizeof(tCircBufHeader);

    return kCircBufOk;
}

//------------------------------------------------------------------------------
/**
\brief  Free circular buffer

\param[in]      pInstance_p         Pointer to the circular buffer instance.

\ingroup module_lib_circbuf
*/
//------------------------------------------------------------------------------
void circbuf_freeBuffer(tCircBufInstance* pInstance_p)
{
    // Check parameter validity
    ASSERT(pInstance_p != NULL);

    OPLK_FREE(pInstance_p->pCircBufHeader);
    pInstance_p->pCircBufHeader = NULL;
    pInstance_p->pCircBuf = NULL;
}

//------------------------------------------------------------------------------
/**
\brief  Connect to circular buffer

The buffer was allocated in the same image, the static instance already points
to it.

\param[in]      pInstance_p         Pointer to the circular buffer instance.

\return The function returns a tCircBufError error code.

\ingroup module_lib_circbuf
*/
//------------------------------------------------------------------------------
tCircBufError circbuf_connectBuffer(tCircBufInstance* pInstance_p)
{
    ASSERT(pInstance_p != NULL);

    if (pInstance_p->pCircBufHeader == NULL)
        return kCircBufNoResource;

    return kCircBufOk;
}

//------------------------------------------------------------------------------
/**
\brief  Disconnect from circular buffer

\param[in]      pInstance_p         Pointer to the circular buffer instance.

\ingroup module_lib_circbuf
*/
//------------------------------------------------------------------------------
void circbuf_disconnectBuffer(tCircBufInstance* pInstance_p)
{
    UNUSED_PARAMETER(pInstance_p);
}

//------------------------------------------------------------------------------
/**
\brief  Lock circular buffer

\param[in]      pInstance_p         Pointer to the circular buffer instance.

\ingroup module_lib_circbuf
*/
//------------------------------------------------------------------------------
void circbuf_lock(tCircBufInstance* pInstance_p)
{
    ASSERT(pInstance_p != NULL);

    xSemaphoreTake((SemaphoreHandle_t)pInstance_p->pCircBufArchInstance, portMAX_DELAY);
}

//------------------------------------------------------------------------------
/**
\brief  Unlock circular buffer

\param[in]      pInstance_p         Pointer to the circular buffer instance.

\ingroup module_lib_circbuf
*/
//------------------------------------------------------------------------------
void circbuf_unlock(tCircBufInstance* pInstance_p)
{
    ASSERT(pInstance_p != NULL);

    xSemaphoreGive((SemaphoreHandle_t)pInstance_p->pCircBufArchInstance);
}
