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

#include <am_mcu_apollo.h>
#include <am_util.h>

#include <nm_app_version.h>
#include <nm_sdk_version.h>

#include "wsf_types.h"

#include "app_api.h"
#include "app_db.h"
#include "app_hw.h"
#include "app_ui.h"
#include "att_api.h"
#include "bstream.h"
#include "dm_api.h"
#include "gatt/gatt_api.h"
#include "hci_api.h"
#include "svc_ch.h"
#include "svc_core.h"
#include "svc_dis.h"
#include "wsf_msg.h"
#include "wsf_trace.h"

#include "custom_api.h"
#include "svc_custom.h"

#include "ble.h"
#include "ble_app_api.h"

#define BLE_APP_DEFAULT_MTU 128
#define BLE_APP_MSG_START   0xA0

enum
{
    BLE_APP_MSG_NOTIFY = BLE_APP_MSG_START,
};

typedef union
{
    wsfMsgHdr_t hdr;
    dmEvt_t dm;
    attsCccEvt_t ccc;
    attEvt_t att;
} ble_app_msg_t;

/**************************************************************************************************
  Configurable Parameters
**************************************************************************************************/

/*! configurable parameters for advertising */
static const appAdvCfg_t ble_app_adv_cfg = {
    {0, 0, 0},    /*! Advertising durations in ms */
    {800, 800, 0} /*! Advertising intervals in 0.625 ms units */
};

/*! configurable parameters for slave */
static const appSlaveCfg_t ble_app_slave_cfg = {
    BLE_APP_CONN_MAX, /*! Maximum connections */
};

/*! configurable parameters for security */
static const appSecCfg_t ble_app_sec_cfg = {
    DM_AUTH_BOND_FLAG, /*! Authentication and bonding flags */
    0,                 /*! Initiator key distribution flags */
    DM_KEY_DIST_LTK,   /*! Responder key distribution flags */
    FALSE,             /*! TRUE if Out-of-band pairing data is present */
    FALSE              /*! TRUE to initiate security upon connection */
};

/*! configurable parameters for connection parameter update */
static appUpdateCfg_t ble_app_conn_update_cfg = {
    0,   /*! Connection idle period in ms before attempting
            connection parameter update; set to zero to disable */
    640, /*! 800ms. Minimum connection interval in 1.25ms units */
    800, /*! 1000ms. Minimum connection interval in 1.25ms units */
    0,   /*! Connection latency */
    900, /*! 9000ms. Supervision timeout in 10ms units */
    5    /*! Number of update attempts before giving up */
};

static const attCfg_t ble_app_att_cfg = {
    15,                    /* ATT server service discovery connection idle timeout in seconds */
    BLE_APP_DEFAULT_MTU,   /* desired ATT MTU */
    ATT_MAX_TRANS_TIMEOUT, /* transcation timeout in seconds */
    4                      /* number of queued prepare writes supported by server */
};

enum
{
    BLE_APP_GATT_SC_CCC_IDX,
    BLE_APP_CUSTOM_TX_CCC_IDX,
    BLE_APP_CUSTOM_RX_CCC_IDX,
    BLE_APP_NUM_CCC_IDX
};

static const attsCccSet_t ble_app_ccc_set[BLE_APP_NUM_CCC_IDX] = {
    {GATT_SC_CH_CCC_HDL, ATT_CLIENT_CFG_INDICATE, DM_SEC_LEVEL_NONE},
    {CUSTOM_TX_CH_CCC_HDL, ATT_CLIENT_CFG_NOTIFY, DM_SEC_LEVEL_NONE},
    {CUSTOM_RX_CH_CCC_HDL, ATT_CLIENT_CFG_NOTIFY, DM_SEC_LEVEL_NONE},
};

/**************************************************************************************************
  Advertising Data
**************************************************************************************************/

/*! advertising data, discoverable mode */
static const uint8_t ble_app_adv_data_disc[] = {
    /*! flags */
    2,                        /*! length */
    DM_ADV_TYPE_FLAGS,        /*! AD type */
    DM_FLAG_LE_GENERAL_DISC | /*! flags */
        DM_FLAG_LE_BREDR_NOT_SUP,

    17,
    DM_ADV_TYPE_128_UUID,
    ATT_UUID_CUSTOM_SERVICE,
};

/*! scan data, discoverable mode */
static const uint8_t ble_app_scan_data_disc[] = {
    /*! device name */
    9,                      /*! length */
    DM_ADV_TYPE_LOCAL_NAME, /*! AD type */
    'N',
    'M',
    '1',
    '8',
    '0',
    '1',
    'x',
    'x',

    17,
    DM_ADV_TYPE_128_UUID,
    ATT_UUID_CUSTOM_SERVICE,
};

/**************************************************************************************************
  Global Variables
**************************************************************************************************/

/*! WSF handler ID */
static wsfHandlerId_t ble_app_handler_id;

/*************************************************************************************************/
/*!
 *  \fn     device_manager_callback
 *
 *  \brief  Application DM callback.
 *
 *  \param  pDmEvt  DM callback event
 *
 *  \return None.
 */
/*************************************************************************************************/
static void device_manager_callback(dmEvt_t *pDmEvt)
{
    dmEvt_t *pMsg;
    uint16_t len;

    len = DmSizeOfEvt(pDmEvt);
    if ((pMsg = WsfMsgAlloc(len)) != NULL)
    {
        memcpy(pMsg, pDmEvt, len);
        WsfMsgSend(ble_app_handler_id, pMsg);
    }
}

/*************************************************************************************************/
/*!
 *  \fn     attribute_callback
 *
 *  \brief  Application ATT callback.
 *
 *  \param  pEvt    ATT callback event
 *
 *  \return None.
 */
/*************************************************************************************************/
static void attribute_callback(attEvt_t *pEvt)
{
    attEvt_t *pMsg;

    if ((pMsg = WsfMsgAlloc(sizeof(attEvt_t) + pEvt->valueLen)) != NULL)
    {
        memcpy(pMsg, pEvt, sizeof(attEvt_t));
        pMsg->pValue = (uint8_t *)(pMsg + 1);
        memcpy(pMsg->pValue, pEvt->pValue, pEvt->valueLen);
        WsfMsgSend(ble_app_handler_id, pMsg);
    }
}

/*************************************************************************************************/
/*!
 *  \fn     client_characteristic_configuration_callback
 *
 *  \brief  Application ATTS client characteristic configuration callback.
 *
 *  \param  pDmEvt  DM callback event
 *
 *  \return None.
 */
/*************************************************************************************************/
static void client_characteristic_configuration_callback(attsCccEvt_t *pEvt)
{
    attsCccEvt_t *pMsg;
    appDbHdl_t dbHdl;

    /* if CCC not set from initialization and there's a device record */
    if ((pEvt->handle != ATT_HANDLE_NONE) &&
        ((dbHdl = AppDbGetHdl((dmConnId_t)pEvt->hdr.param)) != APP_DB_HDL_NONE))
    {
        /* store value in device database */
        AppDbSetCccTblValue(dbHdl, pEvt->idx, pEvt->value);
    }

    if ((pMsg = WsfMsgAlloc(sizeof(attsCccEvt_t))) != NULL)
    {
        memcpy(pMsg, pEvt, sizeof(attsCccEvt_t));
        WsfMsgSend(ble_app_handler_id, pMsg);
    }
}

/*************************************************************************************************/
/*!
 *  \fn     process_client_characteristic_configuration_state_change
 *
 *  \brief  Process CCC state change.
 *
 *  \param  pMsg    Pointer to message.
 *
 *  \return None.
 */
/*************************************************************************************************/
static void process_client_characteristic_configuration_state_change(ble_app_msg_t *pMsg)
{
    if (pMsg->ccc.idx == BLE_APP_CUSTOM_TX_CCC_IDX)
    {
        if (pMsg->ccc.value == ATT_CLIENT_CFG_NOTIFY)
        {
            CustomEnableNotification((dmConnId_t)pMsg->ccc.hdr.param, BLE_APP_CUSTOM_TX_CCC_IDX);
        }
        else
        {
            CustomDisableNotification();
        }
    }
}

/*************************************************************************************************/
/*!
 *  \fn     process_connection_close
 *
 *  \brief  Perform UI actions on connection close.
 *
 *  \param  pMsg    Pointer to message.
 *
 *  \return None.
 */
/*************************************************************************************************/
static void process_connection_close(ble_app_msg_t *pMsg)
{
}

/*************************************************************************************************/
/*!
 *  \fn     discovery_information_service_setup
 *
 *  \brief  Set up Discovery Information Service details
 *
 *  \return None.
 */
/*************************************************************************************************/
static void discovery_information_service_setup(void)
{
    am_util_id_t device_id;
    am_util_id_device(&device_id);

    char buffer[24];
    uint32_t len;

    AttsSetAttr(DIS_MFR_HDL, 3, "NMI");
    AttsSetAttr(DIS_MN_HDL, 8, "NM1801xx");

    len = am_util_stdio_snprintf(buffer,
                                 24,
                                 "%02X %02X %02X %02X",
                                 (uint8_t)(device_id.sMcuCtrlDevice.ui32JedecCID >> 24),
                                 (uint8_t)(device_id.sMcuCtrlDevice.ui32JedecCID >> 16),
                                 (uint8_t)(device_id.sMcuCtrlDevice.ui32JedecCID >> 8),
                                 (uint8_t)(device_id.sMcuCtrlDevice.ui32JedecCID));
    AttsSetAttr(DIS_SID_HDL, len, buffer);

    len = am_util_stdio_snprintf(buffer,
                                 24,
                                 "%02X %02X %02X %02X %02X %02X %02X %02X",
                                 (uint8_t)(device_id.sMcuCtrlDevice.ui32ChipID1 >> 24),
                                 (uint8_t)(device_id.sMcuCtrlDevice.ui32ChipID1 >> 16),
                                 (uint8_t)(device_id.sMcuCtrlDevice.ui32ChipID1 >> 8),
                                 (uint8_t)(device_id.sMcuCtrlDevice.ui32ChipID1),
                                 (uint8_t)(device_id.sMcuCtrlDevice.ui32ChipID0 >> 24),
                                 (uint8_t)(device_id.sMcuCtrlDevice.ui32ChipID0 >> 16),
                                 (uint8_t)(device_id.sMcuCtrlDevice.ui32ChipID0 >> 8),
                                 (uint8_t)(device_id.sMcuCtrlDevice.ui32ChipID0));
    AttsSetAttr(DIS_SN_HDL, len, buffer);

    len = am_util_stdio_snprintf(
        buffer, 16, "%c%u", device_id.ui8ChipRevMaj, device_id.ui8ChipRevMin);
    AttsSetAttr(DIS_HWR_HDL, len, buffer);

    AttsSetAttr(DIS_FWR_HDL, 20, (uint8_t *)nm_sdk_version);
    AttsSetAttr(DIS_SWR_HDL, 20, (uint8_t *)nm_app_version);
}

/*************************************************************************************************/
/*!
 *  \fn     ble_app_setup
 *
 *  \brief  Set up advertising and other procedures that need to be performed after
 *          device reset.
 *
 *  \param  pMsg    Pointer to message.
 *
 *  \return None.
 */
/*************************************************************************************************/
static void ble_app_setup(ble_app_msg_t *pMsg)
{
    discovery_information_service_setup();

    /* set advertising and scan response data for discoverable mode */
    AppAdvSetData(
        APP_ADV_DATA_DISCOVERABLE, sizeof(ble_app_adv_data_disc), (uint8_t *)ble_app_adv_data_disc);
    AppAdvSetData(APP_SCAN_DATA_DISCOVERABLE,
                  sizeof(ble_app_scan_data_disc),
                  (uint8_t *)ble_app_scan_data_disc);

    /* set advertising and scan response data for connectable mode */
    AppAdvSetData(APP_ADV_DATA_CONNECTABLE, 0, NULL);
    AppAdvSetData(APP_SCAN_DATA_CONNECTABLE, 0, NULL);

    /* start advertising; automatically set connectable/discoverable mode and bondable mode */
    AppAdvStart(APP_MODE_AUTO_INIT);
}

/*************************************************************************************************/
/*!
 *  \fn     process_button_press
 *
 *  \brief  Button press callback.
 *
 *  \param  btn    Button press.
 *
 *  \return None.
 */
/*************************************************************************************************/
static void process_button_press(uint8_t btn)
{
    dmConnId_t connId;

    /* button actions when connected */
    if ((connId = AppConnIsOpen()) != DM_CONN_ID_NONE)
    {
        switch (btn)
        {
        case APP_UI_BTN_1_LONG:
            AppConnClose(connId);
            break;
        default:
            break;
        }
    }
    /* button actions when not connected */
    else
    {
        switch (btn)
        {
        case APP_UI_BTN_1_SHORT:
            /* start or restart advertising */
            AppAdvStart(APP_MODE_AUTO_INIT);
            break;

        case APP_UI_BTN_1_MED:
            /* enter discoverable and bondable mode mode */
            AppSetBondable(TRUE);
            AppAdvStart(APP_MODE_DISCOVERABLE);
            break;

        case APP_UI_BTN_1_LONG:
            /* clear bonded device info and restart advertising */
            AppDbDeleteAllRecords();
            AppAdvStart(APP_MODE_AUTO_INIT);
            break;

        default:
            break;
        }
    }
}

/*************************************************************************************************/
/*!
 *  \brief  Discovery callback.
 *
 *  \param  connId    Connection identifier.
 *  \param  status    Service or configuration status.
 *
 *  \return None.
 */
/*************************************************************************************************/
static void process_discovery_callback(dmConnId_t connId, uint8_t status)
{
    switch (status)
    {
    case APP_DISC_INIT:
        break;

    case APP_DISC_READ_DATABASE_HASH:
        /* Read peer's database hash */
        AppDiscReadDatabaseHash(connId);
        break;

    case APP_DISC_SEC_REQUIRED:
        /* request security */
        AppSlaveSecurityReq(connId);
        break;

    case APP_DISC_START:
        /* initialize discovery state */
        break;

    case APP_DISC_FAILED:
        /* Else falls through. */
    case APP_DISC_CMPL:
        /* next discovery state */
        break;

    case APP_DISC_CFG_START:
        /* start configuration */
        break;

    case APP_DISC_CFG_CMPL:
        AppDiscComplete(connId, APP_DISC_CFG_CMPL);
        break;

    case APP_DISC_CFG_CONN_START:
        /* no connection setup configuration for this application */
        break;

    default:
        break;
    }
}

static void process_message(ble_app_msg_t *pMsg)
{
    uint8_t uiEvent = APP_UI_NONE;

    switch (pMsg->hdr.event)
    {
    case BLE_APP_MSG_NOTIFY:
        CustomNotifyClient();
        break;

    case ATTS_HANDLE_VALUE_CNF:
        break;

    case ATTS_CCC_STATE_IND:
        process_client_characteristic_configuration_state_change(pMsg);
        break;

    case ATT_MTU_UPDATE_IND:
        break;

    case DM_CONN_DATA_LEN_CHANGE_IND:
        break;

    case DM_RESET_CMPL_IND:
        AttsCalculateDbHash();
        DmSecGenerateEccKeyReq();
        ble_app_setup(pMsg);
        uiEvent = APP_UI_RESET_CMPL;
        break;

    case DM_ADV_SET_START_IND:
        uiEvent = APP_UI_ADV_SET_START_IND;
        break;

    case DM_ADV_SET_STOP_IND:
        uiEvent = APP_UI_ADV_SET_STOP_IND;
        break;

    case DM_ADV_START_IND:
        uiEvent = APP_UI_ADV_START;
        break;

    case DM_ADV_STOP_IND:
        uiEvent = APP_UI_ADV_STOP;
        break;

    case DM_CONN_OPEN_IND:
        uiEvent = APP_UI_CONN_OPEN;
        break;

    case DM_CONN_CLOSE_IND:
    {
        hciDisconnectCmplEvt_t *evt = (hciDisconnectCmplEvt_t *)pMsg;
        uiEvent = APP_UI_CONN_CLOSE;
        APP_TRACE_INFO1(">>> Connection closed reason 0x%x <<<", evt->reason);
        process_connection_close(pMsg);
    }
    break;

    case DM_CONN_UPDATE_IND:
        break;

    case DM_SEC_PAIR_CMPL_IND:
        DmSecGenerateEccKeyReq();
        uiEvent = APP_UI_SEC_PAIR_CMPL;
        break;

    case DM_SEC_PAIR_FAIL_IND:
        DmSecGenerateEccKeyReq();
        uiEvent = APP_UI_SEC_PAIR_FAIL;
        break;

    case DM_SEC_ENCRYPT_IND:
        uiEvent = APP_UI_SEC_ENCRYPT;
        break;

    case DM_SEC_ENCRYPT_FAIL_IND:
        uiEvent = APP_UI_SEC_ENCRYPT_FAIL;
        break;

    case DM_SEC_AUTH_REQ_IND:
        AppHandlePasskey(&pMsg->dm.authReq);
        break;

    case DM_SEC_ECC_KEY_IND:
        DmSecSetEccKey(&pMsg->dm.eccMsg.data.key);
        break;

    case DM_SEC_COMPARE_IND:
        AppHandleNumericComparison(&pMsg->dm.cnfInd);
        break;

    case DM_PRIV_CLEAR_RES_LIST_IND:
        APP_TRACE_INFO1("Clear resolving list status 0x%02x", pMsg->hdr.status);
        break;

    case DM_HW_ERROR_IND:
        uiEvent = APP_UI_HW_ERROR;
        break;

    default:
        break;
    }

    if (uiEvent != APP_UI_NONE)
    {
        AppUiAction(uiEvent);
    }
}

/*************************************************************************************************/
/*!
 *  \brief  Start sensor application.
 *
 *  \return None.
 */
/*************************************************************************************************/
void ble_app_start(void)
{
    DmRegister(device_manager_callback);
    DmConnRegister(DM_CLIENT_ID_APP, device_manager_callback);
    AttRegister(attribute_callback);
    AttConnRegister(AppServerConnCback);
    AttsCccRegister(BLE_APP_NUM_CCC_IDX,
                    (attsCccSet_t *)ble_app_ccc_set,
                    client_characteristic_configuration_callback);

    /* Register for app framework callbacks */
    AppUiBtnRegister(process_button_press);

    /* Register for app framework discovery callbacks */
    AppDiscRegister(process_discovery_callback);

    /* Initialize attribute server database */
    SvcCoreGattCbackRegister(GattReadCback, GattWriteCback);
    SvcCoreAddGroup();
    SvcDisAddGroup();

    CustomStart();

    GattSetSvcChangedIdx(BLE_APP_GATT_SC_CCC_IDX);

    DmDevReset();
}

/*************************************************************************************************/
/*!
 *  \brief  WSF event handler for application.
 *
 *  \param  event   WSF event mask.
 *  \param  pMsg    WSF message.
 *
 *  \return None.
 */
/*************************************************************************************************/
void ble_app_handle_message(wsfEventMask_t event, wsfMsgHdr_t *pMsg)
{
    if (pMsg != NULL)
    {
        /* process ATT messages */
        if (pMsg->event >= ATT_CBACK_START && pMsg->event <= ATT_CBACK_END)
        {
            AppDiscProcAttMsg((attEvt_t *)pMsg);
            AppServerProcAttMsg(pMsg);
        }
        /* process DM messages */
        else if (pMsg->event >= DM_CBACK_START && pMsg->event <= DM_CBACK_END)
        {
            /* process advertising and connection-related messages */
            AppSlaveProcDmMsg((dmEvt_t *)pMsg);

            /* process security-related messages */
            AppSlaveSecProcDmMsg((dmEvt_t *)pMsg);

            /* process discovery-related messages */
            AppDiscProcDmMsg((dmEvt_t *)pMsg);
        }

        process_message((ble_app_msg_t *)pMsg);
    }
}

/*************************************************************************************************/
/*!
 *  \brief  Application handler init function called during system initialization.
 *
 *  \param  handlerID  WSF handler ID.
 *
 *  \return None.
 */
/*************************************************************************************************/
void ble_app_init(wsfHandlerId_t handlerId)
{
    /* store handler ID */
    ble_app_handler_id = handlerId;

    /* Set configuration pointers */
    pAppAdvCfg = (appAdvCfg_t *)&ble_app_adv_cfg;
    pAppSlaveCfg = (appSlaveCfg_t *)&ble_app_slave_cfg;
    pAppSecCfg = (appSecCfg_t *)&ble_app_sec_cfg;
    pAppUpdateCfg = (appUpdateCfg_t *)&ble_app_conn_update_cfg;
    pAttCfg = (attCfg_t *)&ble_app_att_cfg;

    /* Initialize application framework */
    AppSlaveInit();
    AppServerInit();
}

void ble_app_notify(void)
{
    ble_app_msg_t *msg = WsfMsgAlloc(sizeof(ble_app_msg_t));
    if (msg)
    {
        msg->hdr.event = BLE_APP_MSG_NOTIFY;
        WsfMsgSend(ble_app_handler_id, msg);
    }
}
