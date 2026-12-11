/**
********************************************************************************
\file   kernel/edrv/edrv-esp32.c

\brief  Ethernet driver for the ESP32 internal EMAC (esp_eth)

This file implements the Ethernet driver for the internal EMAC of ESP32 chips
with ESP-IDF. Frames are sent with esp_eth_transmit() and received through an
own input path instead of lwIP. As in the Linux raw socket driver, the Tx
handler is called right after the frame was handed to the EMAC.
\ingroup module_edrv
*******************************************************************************/

/*------------------------------------------------------------------------------
Copyright (c) 2016, B&R Industrial Automation GmbH
Copyright (c) 2013, SYSTEC electronic GmbH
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
#include <common/ami.h>
#include <kernel/edrv.h>
#include <kernel/edrv-esp32.h>

#include <stdatomic.h>

#include "esp_eth.h"
#include "esp_event.h"

//============================================================================//
//            P R I V A T E   D E F I N I T I O N S                           //
//============================================================================//

//------------------------------------------------------------------------------
// const defines
//------------------------------------------------------------------------------
#define EDRV_MAX_FRAME_SIZE     0x0600
#define PROTO_PLK               0x88AB
#define ETH_HEADER_SIZE         14

//------------------------------------------------------------------------------
// local types
//------------------------------------------------------------------------------
typedef struct
{
    tEdrvInitParam      initParam;          ///< Init parameters
    esp_eth_handle_t    hEth;               ///< esp_eth driver handle
    atomic_bool         fStarted;           ///< Frames are passed to the stack
    atomic_bool         fLinkUp;            ///< Link state from the esp_eth events
    UINT32              txErrors;           ///< Frames the EMAC refused
} tEdrvInstance;

//------------------------------------------------------------------------------
// local vars
//------------------------------------------------------------------------------
static tEdrvInstance        edrvInstance_l;
static esp_eth_handle_t     ethHandle_l;

//------------------------------------------------------------------------------
// local function prototypes
//------------------------------------------------------------------------------
static esp_err_t ethInput(esp_eth_handle_t hEth_p, uint8_t* pBuffer_p, uint32_t length_p, void* pPriv_p);
static esp_err_t ethDrop(esp_eth_handle_t hEth_p, uint8_t* pBuffer_p, uint32_t length_p, void* pPriv_p);
static void      ethEvent(void* pArg_p, esp_event_base_t base_p, int32_t id_p, void* pData_p);

//============================================================================//
//            P U B L I C   F U N C T I O N S                                 //
//============================================================================//

//------------------------------------------------------------------------------
/**
\brief  Set the esp_eth handle

\param[in]      ethHandle_p         esp_eth_handle_t of the internal EMAC.

\ingroup module_edrv
*/
//------------------------------------------------------------------------------
void edrv_esp32_setEthHandle(void* ethHandle_p)
{
    ethHandle_l = (esp_eth_handle_t)ethHandle_p;
}

//------------------------------------------------------------------------------
/**
\brief  Ethernet driver initialization

\param[in]      pEdrvInitParam_p    Edrv initialization parameters

\return The function returns a tOplkError error code.

\ingroup module_edrv
*/
//------------------------------------------------------------------------------
tOplkError edrv_init(const tEdrvInitParam* pEdrvInitParam_p)
{
    static const UINT8  aZeroMac[6] = {0};

    // Check parameter validity
    ASSERT(pEdrvInitParam_p != NULL);

    OPLK_MEMSET(&edrvInstance_l, 0, sizeof(edrvInstance_l));

    if (ethHandle_l == NULL)
    {
        DEBUG_LVL_ERROR_TRACE("%s() No esp_eth handle, call edrv_esp32_setEthHandle() first\n", __func__);
        return kErrorEdrvInit;
    }

    edrvInstance_l.initParam = *pEdrvInitParam_p;
    edrvInstance_l.hEth = ethHandle_l;

    // If no MAC address was specified, use the MAC address of the EMAC
    if (OPLK_MEMCMP(edrvInstance_l.initParam.aMacAddr, aZeroMac, 6) == 0)
    {
        if (esp_eth_ioctl(edrvInstance_l.hEth, ETH_CMD_G_MAC_ADDR,
                          edrvInstance_l.initParam.aMacAddr) != ESP_OK)
            return kErrorEdrvInit;
    }

    // esp_eth has no call to read the link state, only events. Until the first
    // event arrives assume a link; a failed transmission does no harm.
    atomic_store(&edrvInstance_l.fLinkUp, true);

    if (esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, ethEvent, NULL) != ESP_OK)
        return kErrorEdrvInit;

    if (esp_eth_update_input_path(edrvInstance_l.hEth, ethInput, &edrvInstance_l) != ESP_OK)
    {
        esp_event_handler_unregister(ETH_EVENT, ESP_EVENT_ANY_ID, ethEvent);
        return kErrorEdrvInit;
    }

    atomic_store(&edrvInstance_l.fStarted, true);

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Ethernet driver shutdown

The EMAC keeps running, received frames are dropped.

\return The function returns a tOplkError error code.

\ingroup module_edrv
*/
//------------------------------------------------------------------------------
tOplkError edrv_exit(void)
{
    atomic_store(&edrvInstance_l.fStarted, false);

    if (edrvInstance_l.hEth != NULL)
    {
        esp_eth_update_input_path(edrvInstance_l.hEth, ethDrop, NULL);
        esp_event_handler_unregister(ETH_EVENT, ESP_EVENT_ANY_ID, ethEvent);
        edrvInstance_l.hEth = NULL;
    }

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Get MAC address

\return The function returns a pointer to the MAC address.

\ingroup module_edrv
*/
//------------------------------------------------------------------------------
const UINT8* edrv_getMacAddr(void)
{
    return edrvInstance_l.initParam.aMacAddr;
}

//------------------------------------------------------------------------------
/**
\brief  Send Tx buffer

The frame is copied into the DMA buffers of the EMAC, then the Tx handler is
called.

\param[in]      pBuffer_p           Tx buffer descriptor

\return The function returns a tOplkError error code.

\ingroup module_edrv
*/
//------------------------------------------------------------------------------
tOplkError edrv_sendTxBuffer(tEdrvTxBuffer* pBuffer_p)
{
    esp_err_t   err;

    // Check parameter validity
    ASSERT(pBuffer_p != NULL);

    if (pBuffer_p->txBufferNumber.pArg != NULL)
        return kErrorInvalidOperation;

    if (atomic_load(&edrvInstance_l.fLinkUp))
    {
        err = esp_eth_transmit(edrvInstance_l.hEth, pBuffer_p->pBuffer, pBuffer_p->txFrameSize);
        if (err != ESP_OK)
        {
            edrvInstance_l.txErrors++;
            DEBUG_LVL_EDRV_TRACE("%s() esp_eth_transmit failed: %d\n", __func__, err);
        }
    }

    /* If there is no link or the EMAC refused the frame, we pretend that the
     * frame is sent and call the Tx handler anyway. Otherwise the stack would
     * hang (as in the Linux drivers). A lost frame is detected by the DLL. */
    if (pBuffer_p->pfnTxHandler != NULL)
        pBuffer_p->pfnTxHandler(pBuffer_p);

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Allocate Tx buffer

\param[in,out]  pBuffer_p           Tx buffer descriptor

\return The function returns a tOplkError error code.

\ingroup module_edrv
*/
//------------------------------------------------------------------------------
tOplkError edrv_allocTxBuffer(tEdrvTxBuffer* pBuffer_p)
{
    // Check parameter validity
    ASSERT(pBuffer_p != NULL);

    if (pBuffer_p->maxBufferSize > EDRV_MAX_FRAME_SIZE)
        return kErrorEdrvNoFreeBufEntry;

    pBuffer_p->pBuffer = OPLK_MALLOC(pBuffer_p->maxBufferSize);
    if (pBuffer_p->pBuffer == NULL)
        return kErrorEdrvNoFreeBufEntry;

    pBuffer_p->txBufferNumber.pArg = NULL;

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Free Tx buffer

\param[in,out]  pBuffer_p           Tx buffer descriptor

\return The function returns a tOplkError error code.

\ingroup module_edrv
*/
//------------------------------------------------------------------------------
tOplkError edrv_freeTxBuffer(tEdrvTxBuffer* pBuffer_p)
{
    void*   pBuffer;

    // Check parameter validity
    ASSERT(pBuffer_p != NULL);

    pBuffer = pBuffer_p->pBuffer;

    // mark buffer as free, before actually freeing it
    pBuffer_p->pBuffer = NULL;

    OPLK_FREE(pBuffer);

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Change Rx filter setup

Not supported, the stack filters in software (as with the Linux drivers).

\ingroup module_edrv
*/
//------------------------------------------------------------------------------
tOplkError edrv_changeRxFilter(tEdrvFilter* pFilter_p,
                               UINT count_p,
                               UINT entryChanged_p,
                               UINT changeFlags_p)
{
    UNUSED_PARAMETER(pFilter_p);
    UNUSED_PARAMETER(count_p);
    UNUSED_PARAMETER(entryChanged_p);
    UNUSED_PARAMETER(changeFlags_p);

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Clear multicast address entry

All multicast frames are received, the call is ignored.

\ingroup module_edrv
*/
//------------------------------------------------------------------------------
tOplkError edrv_clearRxMulticastMacAddr(const UINT8* pMacAddr_p)
{
    UNUSED_PARAMETER(pMacAddr_p);

    return kErrorOk;
}

//------------------------------------------------------------------------------
/**
\brief  Set multicast address entry

All multicast frames are received, the call is ignored.

\ingroup module_edrv
*/
//------------------------------------------------------------------------------
tOplkError edrv_setRxMulticastMacAddr(const UINT8* pMacAddr_p)
{
    UNUSED_PARAMETER(pMacAddr_p);

    return kErrorOk;
}

//============================================================================//
//            P R I V A T E   F U N C T I O N S                               //
//============================================================================//
/// \name Private Functions
/// \{

//------------------------------------------------------------------------------
/**
\brief  esp_eth input path

Runs in the receive task of the EMAC driver. POWERLINK frames of other nodes
are passed to the DLL, everything else is dropped.

\return ESP_OK
*/
//------------------------------------------------------------------------------
static esp_err_t ethInput(esp_eth_handle_t hEth_p, uint8_t* pBuffer_p, uint32_t length_p, void* pPriv_p)
{
    tEdrvInstance*  pInstance = (tEdrvInstance*)pPriv_p;
    tEdrvRxBuffer   rxBuffer;

    UNUSED_PARAMETER(hEth_p);

    if (atomic_load(&pInstance->fStarted) &&
        (length_p >= ETH_HEADER_SIZE) &&
        (ami_getUint16Be(&pBuffer_p[12]) == PROTO_PLK) &&
        (OPLK_MEMCMP(&pBuffer_p[6], pInstance->initParam.aMacAddr, 6) != 0))
    {
        rxBuffer.bufferInFrame = kEdrvBufferLastInFrame;
        rxBuffer.rxFrameSize = length_p;
        rxBuffer.pBuffer = pBuffer_p;
        rxBuffer.pRxTimeStamp = NULL;

        pInstance->initParam.pfnRxHandler(&rxBuffer);
    }

    free(pBuffer_p);

    return ESP_OK;
}

//------------------------------------------------------------------------------
/**
\brief  esp_eth input path after shutdown

\return ESP_OK
*/
//------------------------------------------------------------------------------
static esp_err_t ethDrop(esp_eth_handle_t hEth_p, uint8_t* pBuffer_p, uint32_t length_p, void* pPriv_p)
{
    UNUSED_PARAMETER(hEth_p);
    UNUSED_PARAMETER(length_p);
    UNUSED_PARAMETER(pPriv_p);

    free(pBuffer_p);

    return ESP_OK;
}

//------------------------------------------------------------------------------
/**
\brief  esp_eth event handler

Tracks the link state of the EMAC.
*/
//------------------------------------------------------------------------------
static void ethEvent(void* pArg_p, esp_event_base_t base_p, int32_t id_p, void* pData_p)
{
    esp_eth_handle_t    hEth = (pData_p != NULL) ? *(esp_eth_handle_t*)pData_p : NULL;

    UNUSED_PARAMETER(pArg_p);
    UNUSED_PARAMETER(base_p);

    if (hEth != edrvInstance_l.hEth)
        return;

    if (id_p == ETHERNET_EVENT_CONNECTED)
        atomic_store(&edrvInstance_l.fLinkUp, true);
    else if (id_p == ETHERNET_EVENT_DISCONNECTED)
        atomic_store(&edrvInstance_l.fLinkUp, false);
}

/// \}
