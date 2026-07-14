#pragma once

#include "301/CO_ODinterface.h"
#include "odrive_g4_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OD_CNT_NMT 1
#define OD_CNT_EM 1
#define OD_CNT_SYNC 0
#define OD_CNT_SYNC_PROD 0
#define OD_CNT_STORAGE 0
#define OD_CNT_TIME 0
#define OD_CNT_EM_PROD 1
#define OD_CNT_HB_CONS 0
#define OD_CNT_HB_PROD 1
#define OD_CNT_SDO_SRV 1
#define OD_CNT_SDO_CLI 0
#define OD_CNT_RPDO 0
#define OD_CNT_TPDO 0
#define OD_CNT_LEDS 0
#define OD_CNT_GFC 0
#define OD_CNT_SRDO 0
#define OD_CNT_LSS_SLV 0
#define OD_CNT_LSS_MST 0
#define OD_CNT_GTWA 0
#define OD_CNT_TRACE 0

#define OD_CNT_ARR_1003 8
#define OD_CNT_ARR_1016 0

typedef struct {
    uint32_t x1000_deviceType;
    uint32_t x1014_COB_ID_EMCY;
    uint16_t x1017_producerHeartbeatTime;
    struct {
        uint8_t highestSub_indexSupported;
        uint32_t vendor_ID;
        uint32_t productCode;
        uint32_t revisionNumber;
        uint32_t serialNumber;
    } x1018_identity;
} OD_PERSIST_COMM_t;

typedef struct {
    uint8_t x1001_errorRegister;
    struct {
        uint8_t highestSub_indexSupported;
        uint32_t COB_IDClientToServerRx;
        uint32_t COB_IDServerToClientTx;
    } x1200_SDOServerParameter;
} OD_RAM_t;

typedef struct {
    uint16_t x6040_controlword;
    uint16_t x6041_statusword;
    int8_t x6060_modesOfOperation;
    int8_t x6061_modesOfOperationDisplay;
    int32_t x6064_positionActualValue;
    int32_t x606C_velocityActualValue;
    int16_t x6071_targetTorque;
    int32_t x607A_targetPosition;
    int32_t x60FF_targetVelocity;
} OD_CIA402_t;

extern OD_PERSIST_COMM_t OD_PERSIST_COMM;
extern OD_RAM_t OD_RAM;
extern OD_CIA402_t OD_CIA402;
extern OD_t* OD;

#define OD_ENTRY_H1000 &OD->list[0]
#define OD_ENTRY_H1001 &OD->list[1]
#define OD_ENTRY_H1003 &OD->list[2]
#define OD_ENTRY_H1014 &OD->list[3]
#define OD_ENTRY_H1017 &OD->list[4]
#define OD_ENTRY_H1018 &OD->list[5]
#define OD_ENTRY_H1200 &OD->list[6]
#define OD_ENTRY_H6040 &OD->list[7]
#define OD_ENTRY_H6041 &OD->list[8]
#define OD_ENTRY_H6060 &OD->list[9]
#define OD_ENTRY_H6061 &OD->list[10]
#define OD_ENTRY_H6064 &OD->list[11]
#define OD_ENTRY_H606C &OD->list[12]
#define OD_ENTRY_H6071 &OD->list[13]
#define OD_ENTRY_H607A &OD->list[14]
#define OD_ENTRY_H60FF &OD->list[15]

#ifdef __cplusplus
}
#endif
