/**
********************************************************************************
\file   arch/esp32/target-esp32.h

\brief  Internal definitions of the ESP32 (ESP-IDF/FreeRTOS) port

The file contains the task priorities, stack sizes and the shared event
semaphores used by the FreeRTOS implementations of the openPOWERLINK modules.
\ingroup module_target
*******************************************************************************/

/*------------------------------------------------------------------------------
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


#ifndef _INC_arch_esp32_target_esp32_H_
#define _INC_arch_esp32_target_esp32_H_

//------------------------------------------------------------------------------
// includes
//------------------------------------------------------------------------------
#include <common/oplkinc.h>

//------------------------------------------------------------------------------
// const defines
//------------------------------------------------------------------------------

/* FreeRTOS priorities (configMAX_PRIORITIES is 25 on ESP-IDF). The Linux port
 * uses SCHED_FIFO 75 (high-resolution timer), 55 (kernel events), 50 (Ethernet
 * receive) and 49 (user events, user timers). */
#ifndef CONFIG_ESP32_PRIO_HRESTIMER
#define CONFIG_ESP32_PRIO_HRESTIMER         23
#endif
#ifndef CONFIG_ESP32_PRIO_EVENTK
#define CONFIG_ESP32_PRIO_EVENTK            21
#endif
#ifndef CONFIG_ESP32_PRIO_EVENTU
#define CONFIG_ESP32_PRIO_EVENTU            10
#endif

#ifndef CONFIG_ESP32_STACK_HRESTIMER
#define CONFIG_ESP32_STACK_HRESTIMER        4096
#endif
#ifndef CONFIG_ESP32_STACK_EVENTK
#define CONFIG_ESP32_STACK_EVENTK           6144
#endif
#ifndef CONFIG_ESP32_STACK_EVENTU
#define CONFIG_ESP32_STACK_EVENTU           8192
#endif

/* Core of the openPOWERLINK kernel tasks, tskNO_AFFINITY (0x7FFFFFFF) for any core */
#ifndef CONFIG_ESP32_KERNEL_CORE
#define CONFIG_ESP32_KERNEL_CORE            1
#endif

/* Shared counting semaphores between kernel and user event CAL (the Linux port
 * uses the named semaphores /semUserEvent and /semKernelEvent). */
typedef enum
{
    kTargetEsp32EventSemUser   = 0,
    kTargetEsp32EventSemKernel = 1,
    kTargetEsp32EventSemCount
} eTargetEsp32EventSem;

//------------------------------------------------------------------------------
// function prototypes
//------------------------------------------------------------------------------
#ifdef __cplusplus
extern "C"
{
#endif

void* target_esp32_getEventSem(eTargetEsp32EventSem sem_p);
void  target_esp32_postEventSem(eTargetEsp32EventSem sem_p);
BOOL  target_esp32_waitEventSem(eTargetEsp32EventSem sem_p, UINT32 timeoutMs_p);

#ifdef __cplusplus
}
#endif

#endif /* _INC_arch_esp32_target_esp32_H_ */
