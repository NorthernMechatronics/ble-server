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
#ifndef _SVC_CUSTOM_H_
#define _SVC_CUSTOM_H_

#ifdef __cplusplus
extern "C" {
#endif

#define CUSTOM_CH_MAX_SIZE   (4)

// Custom Service UUID: 87e790b9-c2fd-4b51-838d-4656a0603e45
#define ATT_UUID_CUSTOM_SERVICE  0x45, 0x3e, 0x60, 0xa0, 0x56, 0x46, \
                                0x8d, 0x83, \
                                0x51, 0x4b, \
                                0xfd, 0xc2, \
                                0xb9, 0x90, 0xe7, 0x87


// Custom Service Tx Characteristic: 87e790b9-c2fd-4b51-838d-4656a0603e46
#define ATT_UUID_CUSTOM_TX_CHAR  0x46, 0x3e, 0x60, 0xa0, 0x56, 0x46, \
                                0x8d, 0x83, \
                                0x51, 0x4b, \
                                0xfd, 0xc2, \
                                0xb9, 0x90, 0xe7, 0x87

// Custom Service Rx Characteristic: 87e790b9-c2fd-4b51-838d-4656a0603e47
#define ATT_UUID_CUSTOM_RX_CHAR  0x47, 0x3e, 0x60, 0xa0, 0x56, 0x46, \
                                0x8d, 0x83, \
                                0x51, 0x4b, \
                                0xfd, 0xc2, \
                                0xb9, 0x90, 0xe7, 0x87


#define CUSTOM_START_HDL       0x1000
#define CUSTOM_END_HDL         (CUSTOM_MAX_HDL - 1)

enum
{
    CUSTOM_SVC_HDL = CUSTOM_START_HDL,

    CUSTOM_TX_CH_HDL,
    CUSTOM_TX_HDL,
    CUSTOM_TX_CH_CCC_HDL,

    CUSTOM_RX_CH_HDL,
    CUSTOM_RX_HDL,
    CUSTOM_RX_CH_CCC_HDL,

    CUSTOM_MAX_HDL
};

void SvcCustomAddGroup(void);
void SvcCustomRemoveGroup(void);
void SvcCustomCbackRegister(attsReadCback_t readCback, attsWriteCback_t writeCback);

#ifdef __cplusplus
};
#endif

#endif