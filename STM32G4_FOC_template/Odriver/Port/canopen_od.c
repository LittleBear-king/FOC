#define OD_DEFINITION
#include "OD.h"

OD_PERSIST_COMM_t OD_PERSIST_COMM = {
    .x1000_deviceType = 0x00000000UL,
    .x1014_COB_ID_EMCY = 0x00000080UL,
    .x1017_producerHeartbeatTime = ODRIVE_G4_CANOPEN_HEARTBEAT_MS,
    .x1018_identity = {
        .highestSub_indexSupported = 4,
        .vendor_ID = 0x00000000UL,
        .productCode = 0x00000431UL,
        .revisionNumber = 0x00000001UL,
        .serialNumber = 0x00000000UL,
    },
};

OD_RAM_t OD_RAM = {
    .x1001_errorRegister = 0x00,
    .x1200_SDOServerParameter = {
        .highestSub_indexSupported = 2,
        .COB_IDClientToServerRx = 0x00000600UL,
        .COB_IDServerToClientTx = 0x00000580UL,
    },
};

OD_CIA402_t OD_CIA402 = {
    .x6040_controlword = 0,
    .x6041_statusword = 0,
    .x6060_modesOfOperation = 0,
    .x6061_modesOfOperationDisplay = 0,
    .x6064_positionActualValue = 0,
    .x606C_velocityActualValue = 0,
    .x6071_targetTorque = 0,
    .x607A_targetPosition = 0,
    .x60FF_targetVelocity = 0,
};

typedef struct {
    OD_obj_var_t o_1000_deviceType;
    OD_obj_var_t o_1001_errorRegister;
    OD_obj_array_t o_1003_preDefinedErrorField;
    OD_obj_var_t o_1014_COB_ID_EMCY;
    OD_obj_var_t o_1017_producerHeartbeatTime;
    OD_obj_record_t o_1018_identity[5];
    OD_obj_record_t o_1200_SDOServerParameter[3];
    OD_obj_var_t o_6040_controlword;
    OD_obj_var_t o_6041_statusword;
    OD_obj_var_t o_6060_modesOfOperation;
    OD_obj_var_t o_6061_modesOfOperationDisplay;
    OD_obj_var_t o_6064_positionActualValue;
    OD_obj_var_t o_606C_velocityActualValue;
    OD_obj_var_t o_6071_targetTorque;
    OD_obj_var_t o_607A_targetPosition;
    OD_obj_var_t o_60FF_targetVelocity;
} ODObjs_t;

static CO_PROGMEM ODObjs_t ODObjs = {
    .o_1000_deviceType = {
        .dataOrig = &OD_PERSIST_COMM.x1000_deviceType,
        .attribute = ODA_SDO_R | ODA_MB,
        .dataLength = 4,
    },
    .o_1001_errorRegister = {
        .dataOrig = &OD_RAM.x1001_errorRegister,
        .attribute = ODA_SDO_R,
        .dataLength = 1,
    },
    .o_1003_preDefinedErrorField = {
        .dataOrig0 = NULL,
        .dataOrig = NULL,
        .attribute0 = ODA_SDO_RW,
        .attribute = ODA_SDO_R | ODA_MB,
        .dataElementLength = 4,
        .dataElementSizeof = sizeof(uint32_t),
    },
    .o_1014_COB_ID_EMCY = {
        .dataOrig = &OD_PERSIST_COMM.x1014_COB_ID_EMCY,
        .attribute = ODA_SDO_RW | ODA_MB,
        .dataLength = 4,
    },
    .o_1017_producerHeartbeatTime = {
        .dataOrig = &OD_PERSIST_COMM.x1017_producerHeartbeatTime,
        .attribute = ODA_SDO_RW | ODA_MB,
        .dataLength = 2,
    },
    .o_1018_identity = {
        {
            .dataOrig = &OD_PERSIST_COMM.x1018_identity.highestSub_indexSupported,
            .subIndex = 0,
            .attribute = ODA_SDO_R,
            .dataLength = 1,
        },
        {
            .dataOrig = &OD_PERSIST_COMM.x1018_identity.vendor_ID,
            .subIndex = 1,
            .attribute = ODA_SDO_R | ODA_MB,
            .dataLength = 4,
        },
        {
            .dataOrig = &OD_PERSIST_COMM.x1018_identity.productCode,
            .subIndex = 2,
            .attribute = ODA_SDO_R | ODA_MB,
            .dataLength = 4,
        },
        {
            .dataOrig = &OD_PERSIST_COMM.x1018_identity.revisionNumber,
            .subIndex = 3,
            .attribute = ODA_SDO_R | ODA_MB,
            .dataLength = 4,
        },
        {
            .dataOrig = &OD_PERSIST_COMM.x1018_identity.serialNumber,
            .subIndex = 4,
            .attribute = ODA_SDO_R | ODA_MB,
            .dataLength = 4,
        },
    },
    .o_1200_SDOServerParameter = {
        {
            .dataOrig = &OD_RAM.x1200_SDOServerParameter.highestSub_indexSupported,
            .subIndex = 0,
            .attribute = ODA_SDO_R,
            .dataLength = 1,
        },
        {
            .dataOrig = &OD_RAM.x1200_SDOServerParameter.COB_IDClientToServerRx,
            .subIndex = 1,
            .attribute = ODA_SDO_R | ODA_MB,
            .dataLength = 4,
        },
        {
            .dataOrig = &OD_RAM.x1200_SDOServerParameter.COB_IDServerToClientTx,
            .subIndex = 2,
            .attribute = ODA_SDO_R | ODA_MB,
            .dataLength = 4,
        },
    },
    .o_6040_controlword = {
        .dataOrig = &OD_CIA402.x6040_controlword,
        .attribute = ODA_SDO_RW | ODA_MB,
        .dataLength = 2,
    },
    .o_6041_statusword = {
        .dataOrig = &OD_CIA402.x6041_statusword,
        .attribute = ODA_SDO_R | ODA_MB,
        .dataLength = 2,
    },
    .o_6060_modesOfOperation = {
        .dataOrig = &OD_CIA402.x6060_modesOfOperation,
        .attribute = ODA_SDO_RW,
        .dataLength = 1,
    },
    .o_6061_modesOfOperationDisplay = {
        .dataOrig = &OD_CIA402.x6061_modesOfOperationDisplay,
        .attribute = ODA_SDO_R,
        .dataLength = 1,
    },
    .o_6064_positionActualValue = {
        .dataOrig = &OD_CIA402.x6064_positionActualValue,
        .attribute = ODA_SDO_R | ODA_MB,
        .dataLength = 4,
    },
    .o_606C_velocityActualValue = {
        .dataOrig = &OD_CIA402.x606C_velocityActualValue,
        .attribute = ODA_SDO_R | ODA_MB,
        .dataLength = 4,
    },
    .o_6071_targetTorque = {
        .dataOrig = &OD_CIA402.x6071_targetTorque,
        .attribute = ODA_SDO_RW | ODA_MB,
        .dataLength = 2,
    },
    .o_607A_targetPosition = {
        .dataOrig = &OD_CIA402.x607A_targetPosition,
        .attribute = ODA_SDO_RW | ODA_MB,
        .dataLength = 4,
    },
    .o_60FF_targetVelocity = {
        .dataOrig = &OD_CIA402.x60FF_targetVelocity,
        .attribute = ODA_SDO_RW | ODA_MB,
        .dataLength = 4,
    },
};

static OD_entry_t ODList[] = {
    {0x1000, 0x01, ODT_VAR, &ODObjs.o_1000_deviceType, NULL},
    {0x1001, 0x01, ODT_VAR, &ODObjs.o_1001_errorRegister, NULL},
    {0x1003, OD_CNT_ARR_1003 + 1, ODT_ARR, &ODObjs.o_1003_preDefinedErrorField, NULL},
    {0x1014, 0x01, ODT_VAR, &ODObjs.o_1014_COB_ID_EMCY, NULL},
    {0x1017, 0x01, ODT_VAR, &ODObjs.o_1017_producerHeartbeatTime, NULL},
    {0x1018, 0x05, ODT_REC, &ODObjs.o_1018_identity, NULL},
    {0x1200, 0x03, ODT_REC, &ODObjs.o_1200_SDOServerParameter, NULL},
    {0x6040, 0x01, ODT_VAR, &ODObjs.o_6040_controlword, NULL},
    {0x6041, 0x01, ODT_VAR, &ODObjs.o_6041_statusword, NULL},
    {0x6060, 0x01, ODT_VAR, &ODObjs.o_6060_modesOfOperation, NULL},
    {0x6061, 0x01, ODT_VAR, &ODObjs.o_6061_modesOfOperationDisplay, NULL},
    {0x6064, 0x01, ODT_VAR, &ODObjs.o_6064_positionActualValue, NULL},
    {0x606C, 0x01, ODT_VAR, &ODObjs.o_606C_velocityActualValue, NULL},
    {0x6071, 0x01, ODT_VAR, &ODObjs.o_6071_targetTorque, NULL},
    {0x607A, 0x01, ODT_VAR, &ODObjs.o_607A_targetPosition, NULL},
    {0x60FF, 0x01, ODT_VAR, &ODObjs.o_60FF_targetVelocity, NULL},
    {0x0000, 0x00, 0, NULL, NULL},
};

static OD_t OD_data = {
    (sizeof(ODList) / sizeof(ODList[0])) - 1,
    &ODList[0],
};

OD_t* OD = &OD_data;
