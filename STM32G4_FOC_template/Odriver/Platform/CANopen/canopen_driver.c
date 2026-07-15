#include <Platform/product_config.h>

#if ODRIVE_G4_ENABLE_CANOPEN_NODE

#include <string.h>

#include "301/CO_driver.h"
#include <Platform/CANopen/canopen.hpp>
#include "fdcan.h"

#define ODRV_CANOPEN_EXT_BASE       (0x18FF0000UL)
#define ODRV_CANOPEN_EXT_MASK       (0x1FFF0000UL)
#define ODRV_CANOPEN_NODE_MASK      (0x0000007FUL)

volatile uint32_t odrv_canopen_rx_count = 0U;
volatile uint32_t odrv_canopen_tx_count = 0U;

static CO_CANmodule_t* active_module = NULL;

static uint32_t canopen_to_ext_id(uint16_t ident)
{
    const uint32_t node_id = ident & ODRV_CANOPEN_NODE_MASK;
    const uint32_t function = ident & 0x0780U;

    switch (function) {
        case 0x000U: return ODRV_CANOPEN_EXT_BASE | 0x0000U;
        case 0x080U: return ODRV_CANOPEN_EXT_BASE | 0x0800U | node_id;
        case 0x180U: return ODRV_CANOPEN_EXT_BASE | 0x1800U | node_id;
        case 0x200U: return ODRV_CANOPEN_EXT_BASE | 0x2000U | node_id;
        case 0x580U: return ODRV_CANOPEN_EXT_BASE | 0x5800U | node_id;
        case 0x600U: return ODRV_CANOPEN_EXT_BASE | 0x6000U | node_id;
        case 0x700U: return ODRV_CANOPEN_EXT_BASE | 0x7000U | node_id;
        default:     return ODRV_CANOPEN_EXT_BASE | ((uint32_t)ident & 0x07FFU);
    }
}

static bool ext_id_to_canopen(uint32_t ext_id, uint16_t* ident)
{
    if ((ext_id & ODRV_CANOPEN_EXT_MASK) != ODRV_CANOPEN_EXT_BASE) {
        return false;
    }

    const uint32_t service = ext_id & 0x0000FF80UL;
    const uint32_t node_id = ext_id & ODRV_CANOPEN_NODE_MASK;

    switch (service) {
        case 0x0000U: *ident = 0x000U; return true;
        case 0x0080U: *ident = (uint16_t)(0x080U | node_id); return true;
        case 0x1800U: *ident = (uint16_t)(0x180U | node_id); return true;
        case 0x2000U: *ident = (uint16_t)(0x200U | node_id); return true;
        case 0x5800U: *ident = (uint16_t)(0x580U | node_id); return true;
        case 0x6000U: *ident = (uint16_t)(0x600U | node_id); return true;
        case 0x7000U: *ident = (uint16_t)(0x700U | node_id); return true;
        default: return false;
    }
}

static uint32_t dlc_from_len(uint8_t len)
{
    switch (len) {
        case 0: return FDCAN_DLC_BYTES_0;
        case 1: return FDCAN_DLC_BYTES_1;
        case 2: return FDCAN_DLC_BYTES_2;
        case 3: return FDCAN_DLC_BYTES_3;
        case 4: return FDCAN_DLC_BYTES_4;
        case 5: return FDCAN_DLC_BYTES_5;
        case 6: return FDCAN_DLC_BYTES_6;
        case 7: return FDCAN_DLC_BYTES_7;
        default: return FDCAN_DLC_BYTES_8;
    }
}

static uint8_t len_from_dlc(uint32_t dlc)
{
    return (uint8_t)((dlc >> 16U) & 0x0FU);
}

static bool send_buffer(CO_CANtx_t* buffer)
{
    FDCAN_TxHeaderTypeDef header = {0};

    header.Identifier = canopen_to_ext_id(buffer->ident);
    header.IdType = FDCAN_EXTENDED_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = dlc_from_len(buffer->DLC);
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0U;

    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, buffer->data) == HAL_OK) {
        odrv_canopen_tx_count++;
        return true;
    }

    return false;
}

void CO_CANsetConfigurationMode(void* CANptr)
{
    (void)CANptr;
    (void)HAL_FDCAN_Stop(&hfdcan1);
}

void CO_CANsetNormalMode(CO_CANmodule_t* CANmodule)
{
    if (HAL_FDCAN_Start(&hfdcan1) == HAL_OK) {
        CANmodule->CANnormal = true;
    }
}

CO_ReturnError_t CO_CANmodule_init(CO_CANmodule_t* CANmodule, void* CANptr, CO_CANrx_t rxArray[],
                                   uint16_t rxSize, CO_CANtx_t txArray[], uint16_t txSize,
                                   uint16_t CANbitRate)
{
    (void)CANbitRate;

    if ((CANmodule == NULL) || (rxArray == NULL) || (txArray == NULL)) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }

    CANmodule->CANptr = CANptr;
    CANmodule->rxArray = rxArray;
    CANmodule->rxSize = rxSize;
    CANmodule->txArray = txArray;
    CANmodule->txSize = txSize;
    CANmodule->CANerrorStatus = 0U;
    CANmodule->CANnormal = false;
    CANmodule->useCANrxFilters = false;
    CANmodule->bufferInhibitFlag = false;
    CANmodule->firstCANtxMessage = true;
    CANmodule->CANtxCount = 0U;
    CANmodule->errOld = 0U;

    for (uint16_t i = 0U; i < rxSize; ++i) {
        rxArray[i].ident = 0U;
        rxArray[i].mask = 0xFFFFU;
        rxArray[i].object = NULL;
        rxArray[i].CANrx_callback = NULL;
    }

    for (uint16_t i = 0U; i < txSize; ++i) {
        txArray[i].bufferFull = false;
        txArray[i].syncFlag = false;
    }

    FDCAN_FilterTypeDef filter = {0};
    filter.IdType = FDCAN_EXTENDED_ID;
    filter.FilterIndex = 0U;
    filter.FilterType = FDCAN_FILTER_RANGE;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = ODRV_CANOPEN_EXT_BASE;
    filter.FilterID2 = ODRV_CANOPEN_EXT_BASE | 0x0000FFFFUL;

    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }

    if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                                   FDCAN_IT_RX_FIFO0_FULL |
                                                   FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                                                   FDCAN_IT_BUS_OFF |
                                                   FDCAN_IT_ERROR_WARNING |
                                                   FDCAN_IT_ERROR_PASSIVE, 0U) != HAL_OK) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }

    active_module = CANmodule;
    return CO_ERROR_NO;
}

void CO_CANmodule_disable(CO_CANmodule_t* CANmodule)
{
    if (CANmodule != NULL) {
        CANmodule->CANnormal = false;
    }
    (void)HAL_FDCAN_Stop(&hfdcan1);
}

CO_ReturnError_t CO_CANrxBufferInit(CO_CANmodule_t* CANmodule, uint16_t index, uint16_t ident,
                                    uint16_t mask, bool_t rtr, void* object,
                                    void (*CANrx_callback)(void* object, void* message))
{
    if ((CANmodule == NULL) || (object == NULL) || (CANrx_callback == NULL) || (index >= CANmodule->rxSize)) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }

    CO_CANrx_t* buffer = &CANmodule->rxArray[index];
    buffer->object = object;
    buffer->CANrx_callback = CANrx_callback;
    buffer->ident = ident & 0x07FFU;
    if (rtr) {
        buffer->ident |= 0x0800U;
    }
    buffer->mask = (mask & 0x07FFU) | 0x0800U;

    return CO_ERROR_NO;
}

CO_CANtx_t* CO_CANtxBufferInit(CO_CANmodule_t* CANmodule, uint16_t index, uint16_t ident,
                               bool_t rtr, uint8_t noOfBytes, bool_t syncFlag)
{
    (void)rtr;

    if ((CANmodule == NULL) || (index >= CANmodule->txSize)) {
        return NULL;
    }

    CO_CANtx_t* buffer = &CANmodule->txArray[index];
    buffer->ident = ident & 0x07FFU;
    buffer->DLC = (noOfBytes <= 8U) ? noOfBytes : 8U;
    memset(buffer->data, 0, sizeof(buffer->data));
    buffer->bufferFull = false;
    buffer->syncFlag = syncFlag;

    return buffer;
}

CO_ReturnError_t CO_CANsend(CO_CANmodule_t* CANmodule, CO_CANtx_t* buffer)
{
    CO_ReturnError_t err = CO_ERROR_NO;

    if ((CANmodule == NULL) || (buffer == NULL)) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }

    if (buffer->bufferFull) {
        if (!CANmodule->firstCANtxMessage) {
            CANmodule->CANerrorStatus |= CO_CAN_ERRTX_OVERFLOW;
        }
        err = CO_ERROR_TX_OVERFLOW;
    }

    CO_LOCK_CAN_SEND(CANmodule);
    if (send_buffer(buffer)) {
        CANmodule->bufferInhibitFlag = buffer->syncFlag;
        CANmodule->firstCANtxMessage = false;
    } else if (!buffer->bufferFull) {
        buffer->bufferFull = true;
        CANmodule->CANtxCount++;
    }
    CO_UNLOCK_CAN_SEND(CANmodule);

    return err;
}

void CO_CANclearPendingSyncPDOs(CO_CANmodule_t* CANmodule)
{
    if (CANmodule == NULL) {
        return;
    }

    CO_LOCK_CAN_SEND(CANmodule);
    for (uint16_t i = 0U; i < CANmodule->txSize; ++i) {
        CO_CANtx_t* buffer = &CANmodule->txArray[i];
        if (buffer->bufferFull && buffer->syncFlag) {
            buffer->bufferFull = false;
            CANmodule->CANtxCount--;
            CANmodule->CANerrorStatus |= CO_CAN_ERRTX_PDO_LATE;
        }
    }
    CANmodule->bufferInhibitFlag = false;
    CO_UNLOCK_CAN_SEND(CANmodule);
}

void CO_CANmodule_process(CO_CANmodule_t* CANmodule)
{
    if (CANmodule == NULL) {
        return;
    }

    CO_LOCK_CAN_SEND(CANmodule);
    if (CANmodule->CANtxCount != 0U) {
        for (uint16_t i = 0U; i < CANmodule->txSize; ++i) {
            CO_CANtx_t* buffer = &CANmodule->txArray[i];
            if (buffer->bufferFull && send_buffer(buffer)) {
                buffer->bufferFull = false;
                CANmodule->CANtxCount--;
                CANmodule->bufferInhibitFlag = buffer->syncFlag;
            }
        }
    }
    CO_UNLOCK_CAN_SEND(CANmodule);

    FDCAN_ProtocolStatusTypeDef protocol_status = {0};
    uint16_t status = CANmodule->CANerrorStatus;

    if (HAL_FDCAN_GetProtocolStatus(&hfdcan1, &protocol_status) == HAL_OK) {
        if (protocol_status.BusOff != 0U) {
            status |= CO_CAN_ERRTX_BUS_OFF;
        } else {
            status &= (uint16_t)~CO_CAN_ERRTX_BUS_OFF;
        }

        if (protocol_status.ErrorPassive != 0U) {
            status |= CO_CAN_ERRRX_PASSIVE | CO_CAN_ERRTX_PASSIVE;
        }
    }

    CANmodule->CANerrorStatus = status;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo0ITs)
{
    if ((hfdcan != &hfdcan1) || (active_module == NULL)) {
        return;
    }

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U) {
        active_module->CANerrorStatus |= CO_CAN_ERRRX_OVERFLOW;
    }

    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0U) {
        FDCAN_RxHeaderTypeDef header = {0};
        CO_CANrxMsg_t rx_msg = {0};

        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &header, rx_msg.data) != HAL_OK) {
            break;
        }

        if ((header.IdType != FDCAN_EXTENDED_ID) ||
            !ext_id_to_canopen(header.Identifier, &rx_msg.ident)) {
            continue;
        }

        rx_msg.DLC = len_from_dlc(header.DataLength);
        odrv_canopen_rx_count++;

        for (uint16_t i = 0U; i < active_module->rxSize; ++i) {
            CO_CANrx_t* buffer = &active_module->rxArray[i];
            if ((((rx_msg.ident ^ buffer->ident) & buffer->mask) == 0U) &&
                (buffer->CANrx_callback != NULL)) {
                buffer->CANrx_callback(buffer->object, &rx_msg);
                break;
            }
        }
    }
}

#endif
