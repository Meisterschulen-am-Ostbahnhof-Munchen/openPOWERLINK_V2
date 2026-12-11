/**
********************************************************************************
\file   proj/esp32/liboplkmn/oplkcfg.h

\brief  Configuration options for the openPOWERLINK MN library on ESP32

This file contains the configuration options for the openPOWERLINK MN library
on ESP32 (ESP-IDF/FreeRTOS), kernel and user part in one image. Compared to
the Linux MN there is no virtual Ethernet, no IP and no SDO over UDP, and the
number of SDO connections is small.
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


#ifndef _INC_oplkcfg_H_
#define _INC_oplkcfg_H_

//==============================================================================
// generic defines which for whole openPOWERLINK stack
//==============================================================================

#ifndef BENCHMARK_MODULES
#define BENCHMARK_MODULES                           0
#endif

// Default debug level:
// Only debug traces of these modules will be compiled which flags are set in define DEF_DEBUG_LVL.
#ifndef DEF_DEBUG_LVL
#define DEF_DEBUG_LVL                               0xC0000000L
#endif

// Period of the kernel heartbeat check in oplk_checkKernelStack()
#define CONFIG_CHECK_HEARTBEAT_PERIOD               1000        // 1000 ms

// FreeRTOS task priorities and stack sizes, see src/arch/esp32/target-esp32.h
//#define CONFIG_ESP32_PRIO_HRESTIMER               23
//#define CONFIG_ESP32_PRIO_EVENTK                  21
//#define CONFIG_ESP32_PRIO_EVENTU                  10
//#define CONFIG_ESP32_KERNEL_CORE                  1

//==============================================================================
// Ethernet driver (Edrv) specific defines
//==============================================================================

// Call Tx handler (i.e. edrv_sendTxBuffer) as soon as it is possible
#define CONFIG_EDRV_AUTO_RESPONSE_DELAY             FALSE

// Do not use diagnostics of the Ethernet driver
#define CONFIG_EDRV_USE_DIAGNOSTICS                 FALSE

//==============================================================================
// openPOWERLINK modules
//==============================================================================

#define CONFIG_INCLUDE_NMT_MN
#define CONFIG_INCLUDE_PDO
#define CONFIG_INCLUDE_SDOS
#define CONFIG_INCLUDE_SDOC
#define CONFIG_INCLUDE_SDO_ASND
#define CONFIG_INCLUDE_SDO_RW_MULTIPLE
#define CONFIG_INCLUDE_CFM

// not on ESP32: virtual Ethernet, IP, SDO over UDP, PRes forwarding, SoC time forwarding
#undef CONFIG_INCLUDE_VETH
#undef CONFIG_INCLUDE_IP
#undef CONFIG_INCLUDE_SDO_UDP
#undef CONFIG_INCLUDE_PRES_FORWARD
#undef CONFIG_INCLUDE_SOC_TIME_FORWARD

#define CONFIG_DLLCAL_QUEUE                         CIRCBUF_QUEUE

//==============================================================================
// DLL module specific defines
//==============================================================================

// CN supports PRes Chaining
#define CONFIG_DLL_PRES_CHAINING_CN                 FALSE

// Defines the sync processing point (SoC, the SoC is started by the high-resolution timer)
#define CONFIG_DLL_PROCESS_SYNC                     DLL_PROCESS_SYNC_ON_SOC

// Disable deferred release of rx-buffers, the esp_eth buffer is freed after the Rx handler
#define CONFIG_DLL_DEFERRED_RXFRAME_RELEASE_SYNC    FALSE
#define CONFIG_DLL_DEFERRED_RXFRAME_RELEASE_ASYNC   FALSE

//==============================================================================
// OBD specific defines
//==============================================================================

// Switch this define to TRUE if the OBD shall check the object range
#define CONFIG_OBD_CHECK_OBJECT_RANGE               TRUE

// set this define to TRUE if there are strings or domains in OD, which
// may be changed in object size and/or object data pointer by its object
// callback function (called event kObdEvWrStringDomain)
#define CONFIG_OBD_USE_STRING_DOMAIN_IN_RAM         TRUE

#if defined(CONFIG_INCLUDE_CFM)
// the application sets the path with oplk_setCdcFilename(), e.g. "/data/mnobd.cdc"
#define CONFIG_OBD_DEF_CONCISEDCF_FILENAME          "mnobd.cdc"
#define CONFIG_CFM_CONFIGURE_CYCLE_LENGTH           TRUE
#endif

#define CONFIG_OBD_INCLUDE_A000_TO_DEVICE_PART      TRUE

//==============================================================================
// Timer module specific defines
//==============================================================================

// if TRUE the high resolution timer module will be used (must always be TRUE!)
#define CONFIG_TIMER_USE_HIGHRES                    TRUE

//==============================================================================
// SDO module specific defines
//==============================================================================

// Maximum number of SDO connections (Linux MN: 100), each costs about 1.6 KB in sdoseq
#define CONFIG_SDO_MAX_CONNECTION_ASND              8
#define CONFIG_SDO_MAX_CONNECTION_SEQ               8
#define CONFIG_SDO_MAX_CONNECTION_COM               8

#endif // _INC_oplkcfg_H_
