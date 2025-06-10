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
#include "wsf_types.h"
#include "att_api.h"
#include "util/bstream.h"
#include "svc_cfg.h"
#include "svc_custom.h"

/*! Characteristic read permissions */
#ifndef CUSTOM_SEC_PERMIT_READ
#define CUSTOM_SEC_PERMIT_READ SVC_SEC_PERMIT_READ
#endif

/*! Characteristic write permissions */
#ifndef CUSTOM_SEC_PERMIT_WRITE
#define CUSTOM_SEC_PERMIT_WRITE SVC_SEC_PERMIT_WRITE
#endif

// Custom service declaration
static const uint8_t customSvcVal[] = { ATT_UUID_CUSTOM_SERVICE };
static const uint16_t customSvcLen = sizeof(customSvcVal);


static const uint8_t txChVal[] = { ATT_PROP_READ | ATT_PROP_NOTIFY, UINT16_TO_BYTES(CUSTOM_TX_HDL), ATT_UUID_CUSTOM_TX_CHAR };
static const uint16_t txChLen = sizeof(txChVal);

static const uint8_t txChUuid[] = { ATT_UUID_CUSTOM_TX_CHAR };
static uint8_t txVal[CUSTOM_CH_MAX_SIZE] = { 0 };
static const uint16_t txValLen = sizeof(txVal);

static uint8_t txChCccVal[] = { 0x00, 0x00 };
static const uint16_t txChCccLen = sizeof(txChCccVal);


static const uint8_t rxChVal[] = { ATT_PROP_WRITE_NO_RSP, UINT16_TO_BYTES(CUSTOM_RX_HDL), ATT_UUID_CUSTOM_RX_CHAR };
static const uint16_t rxChLen = sizeof(rxChVal);

static const uint8_t rxChUuid[] = { ATT_UUID_CUSTOM_RX_CHAR };
static uint8_t rxVal[CUSTOM_CH_MAX_SIZE] = { 0 };
static const uint16_t rxValLen = sizeof(rxVal);

static uint8_t rxChCccVal[] = { 0x00, 0x00 };
static const uint16_t rxChCccLen = sizeof(rxChCccVal);


static const attsAttr_t customSvcList[] =
{
    {
        attPrimSvcUuid,
        (uint8_t *)customSvcVal,
        (uint16_t *)&customSvcLen,
        sizeof(customSvcVal),
        0,
        ATTS_PERMIT_READ
    },

    {
        attChUuid,
        (uint8_t *)txChVal,
        (uint16_t *)&txChLen,
        sizeof(txChVal),
        0,
        ATTS_PERMIT_READ
    },
    {
        txChUuid,
        (uint8_t *)txVal,
        (uint16_t *)&txValLen,
        sizeof(txVal),
        ATTS_SET_UUID_128 | ATTS_SET_READ_CBACK | ATTS_SET_VARIABLE_LEN,
        CUSTOM_SEC_PERMIT_READ
    },
    {
        attCliChCfgUuid,
        (uint8_t *)txChCccVal,
        (uint16_t *)&txChCccLen,
        sizeof(txChCccVal),
        ATTS_SET_CCC,
        (CUSTOM_SEC_PERMIT_READ | CUSTOM_SEC_PERMIT_WRITE)
    },

    {
        attChUuid,
        (uint8_t *)rxChVal,
        (uint16_t *)&rxChLen,
        sizeof(rxChVal),
        0,
        ATTS_PERMIT_READ
    },
    {
        rxChUuid,
        (uint8_t *)rxVal,
        (uint16_t *)&rxValLen,
        sizeof(rxVal),
        ATTS_SET_UUID_128 | ATTS_SET_WRITE_CBACK | ATTS_SET_VARIABLE_LEN,
        CUSTOM_SEC_PERMIT_WRITE
    },
    {
        attCliChCfgUuid,
        (uint8_t *)rxChCccVal,
        (uint16_t *)&rxChCccLen,
        sizeof(rxChCccVal),
        ATTS_SET_CCC,
        (CUSTOM_SEC_PERMIT_READ | CUSTOM_SEC_PERMIT_WRITE)
    },

};

static attsGroup_t svcCustomGroup =
{
    NULL,
    (attsAttr_t *)customSvcList,
    NULL,
    NULL,
    CUSTOM_START_HDL,
    CUSTOM_END_HDL
};

void SvcCustomAddGroup(void)
{
    AttsAddGroup(&svcCustomGroup);
}

void SvcCustomRemoveGroup(void)
{
    AttsRemoveGroup(CUSTOM_START_HDL);
}

void SvcCustomCbackRegister(attsReadCback_t readCback, attsWriteCback_t writeCback)
{
    svcCustomGroup.readCback = readCback;
    svcCustomGroup.writeCback = writeCback;
}

