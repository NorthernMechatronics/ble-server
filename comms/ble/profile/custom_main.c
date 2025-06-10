/*
 *  BSD 3-Clause License
 *
 * Copyright (c) 2024, Northern Mechatronics, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 *    list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
#include <string.h>
#include "wsf_types.h"
#include "wsf_assert.h"
#include "wsf_trace.h"
#include "util/bstream.h"
#include "att_api.h"
#include "svc_ch.h"
#include "svc_custom.h"
#include "custom_api.h"

static custom_decode_handler_t custom_decode_handler = NULL;

static dmConnId_t CustomConnId = DM_CONN_ID_NONE;
static uint8_t CustomCccIdx;

#define CUSTOM_ATTRIBUTE_SIZE    (CUSTOM_CH_MAX_SIZE - ATT_VALUE_NTF_LEN)
static uint8_t CustomTxBuffer[CUSTOM_ATTRIBUTE_SIZE];
static uint8_t CustomRxBuffer[CUSTOM_ATTRIBUTE_SIZE];

static uint8_t customReadCback(dmConnId_t connId, uint16_t handle, uint8_t operation,
                            uint16_t offset, attsAttr_t *pAttr)
{
    if (handle == CUSTOM_TX_HDL)
    {
        size_t length = *pAttr->pLen;
        memcpy(&pAttr->pValue[0], CustomTxBuffer, CUSTOM_ATTRIBUTE_SIZE);
    }
    else
    {
        return ATT_ERR_NOT_SUP;
    }

    return ATT_SUCCESS;
}
static uint8_t customWriteCback(dmConnId_t connId, uint16_t handle, uint8_t operation,
                                    uint16_t offset, uint16_t len, uint8_t *pValue,
                                    attsAttr_t *pAttr)
{
    if (handle == CUSTOM_RX_HDL)
    {
        memcpy(CustomRxBuffer, &pValue[offset], len);
        if (custom_decode_handler)
        {
            custom_decode_handler(CustomRxBuffer, len);
        }
    }
    else
    {
        return ATT_ERR_NOT_SUP;
    }

    return ATT_SUCCESS;
}

void CustomStart(void)
{
    memset(CustomTxBuffer, 0, CUSTOM_ATTRIBUTE_SIZE);

    SvcCustomCbackRegister(customReadCback, customWriteCback);
    SvcCustomAddGroup();
}

bool_t CustomIsNotificationStarted(void)
{
    return CustomConnId != DM_CONN_ID_NONE;
}

void CustomEnableNotification(dmConnId_t connId, uint8_t cccIdx)
{
    CustomConnId = connId;
    CustomCccIdx = cccIdx;
}

void CustomDisableNotification(void)
{
    CustomConnId = DM_CONN_ID_NONE;
}

void CustomUpdateAttribute(size_t offset, const uint8_t *data, size_t len)
{
    memcpy(&CustomTxBuffer[offset], data, len);
}

void CustomNotifyClient(void)
{
    if (!CustomIsNotificationStarted())
    {
        return;
    }

    if (CustomConnId == DM_CONN_ID_NONE ||
       !AttsCccEnabled(CustomConnId, CustomCccIdx))
    {
        return;
    }

    AttsHandleValueNtf(CustomConnId, CUSTOM_TX_HDL, sizeof(CustomTxBuffer), CustomTxBuffer);
}

void CustomRegisterDecodeHandler(custom_decode_handler_t handler)
{
    custom_decode_handler = handler;
}
