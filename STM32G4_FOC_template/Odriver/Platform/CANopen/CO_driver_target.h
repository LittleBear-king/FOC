/*
 * CANopenNode target definitions for the STM32G4 FDCAN ODrive port.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cmsis_gcc.h"
#include "stm32g4xx.h"
#include <Platform/product_config.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CO_USE_GLOBALS

#define CO_CONFIG_GLOBAL_FLAG_CALLBACK_PRE (0)
#define CO_CONFIG_GLOBAL_RT_FLAG_CALLBACK_PRE (0)
#define CO_CONFIG_GLOBAL_FLAG_TIMERNEXT CO_CONFIG_FLAG_TIMERNEXT
#define CO_CONFIG_GLOBAL_FLAG_OD_DYNAMIC (0)

#define CO_CONFIG_NMT (CO_CONFIG_FLAG_TIMERNEXT)
#define CO_CONFIG_HB_CONS (0)
#define CO_CONFIG_NODE_GUARDING (0)
#define CO_CONFIG_EM (CO_CONFIG_EM_PRODUCER | CO_CONFIG_EM_HISTORY | CO_CONFIG_FLAG_TIMERNEXT)
#define CO_CONFIG_EM_ERR_STATUS_BITS_COUNT (80)
#define CO_CONFIG_ERR_CONDITION_GENERIC (em->errorStatusBits[5] != 0)
#define CO_CONFIG_SDO_SRV (CO_CONFIG_SDO_SRV_SEGMENTED | CO_CONFIG_FLAG_TIMERNEXT)
#define CO_CONFIG_SDO_SRV_BUFFER_SIZE (32)
#define CO_CONFIG_SDO_CLI (0)
#define CO_CONFIG_TIME (0)
#define CO_CONFIG_SYNC (0)
#define CO_CONFIG_PDO (CO_CONFIG_RPDO_ENABLE | \
                       CO_CONFIG_TPDO_ENABLE | \
                       CO_CONFIG_TPDO_TIMERS_ENABLE | \
                       CO_CONFIG_PDO_OD_IO_ACCESS | \
                       CO_CONFIG_FLAG_TIMERNEXT)
#define CO_CONFIG_STORAGE (0)
#define CO_CONFIG_LEDS (0)
#define CO_CONFIG_GFC (0)
#define CO_CONFIG_SRDO (0)
#define CO_CONFIG_LSS (0)
#define CO_CONFIG_GTWA (0)
#define CO_CONFIG_TRACE (0)

#define CO_LITTLE_ENDIAN
#define CO_SWAP_16(x) (x)
#define CO_SWAP_32(x) (x)
#define CO_SWAP_64(x) (x)

typedef uint_fast8_t bool_t;
typedef float float32_t;
typedef double float64_t;

typedef struct {
    uint16_t ident;
    uint8_t DLC;
    uint8_t data[8];
} CO_CANrxMsg_t;

static inline uint16_t CO_CANrxMsg_readIdent(void* rxMsg)
{
    return ((CO_CANrxMsg_t*)rxMsg)->ident;
}

static inline uint8_t CO_CANrxMsg_readDLC(void* rxMsg)
{
    return ((CO_CANrxMsg_t*)rxMsg)->DLC;
}

static inline const uint8_t* CO_CANrxMsg_readData(void* rxMsg)
{
    return &((CO_CANrxMsg_t*)rxMsg)->data[0];
}

typedef struct {
    uint16_t ident;
    uint16_t mask;
    void* object;
    void (*CANrx_callback)(void* object, void* message);
} CO_CANrx_t;

typedef struct {
    uint16_t ident;
    uint8_t DLC;
    uint8_t data[8];
    volatile bool_t bufferFull;
    volatile bool_t syncFlag;
} CO_CANtx_t;

typedef struct {
    void* CANptr;
    CO_CANrx_t* rxArray;
    uint16_t rxSize;
    CO_CANtx_t* txArray;
    uint16_t txSize;
    uint16_t CANerrorStatus;
    volatile bool_t CANnormal;
    volatile bool_t useCANrxFilters;
    volatile bool_t bufferInhibitFlag;
    volatile bool_t firstCANtxMessage;
    volatile uint16_t CANtxCount;
    uint32_t errOld;
} CO_CANmodule_t;

typedef struct {
    void* addr;
    size_t len;
    uint8_t subIndexOD;
    uint8_t attr;
    void* addrNV;
} CO_storage_entry_t;

/*
 * CANopen TX state is shared with the FDCAN interrupt handlers.  Do not use
 * PRIMASK here: globally disabling interrupts can block the TIM1 update and
 * motor-control IRQs long enough to trip ERROR_CONTROL_DEADLINE_MISSED.
 * Mask only the two FDCAN interrupt lines and restore their previous state.
 */
static inline uint32_t co_fdcan_irq_lock(void)
{
    uint32_t enabled = 0U;

    if (NVIC_GetEnableIRQ(FDCAN1_IT0_IRQn) != 0U) {
        enabled |= 1U;
    }
    if (NVIC_GetEnableIRQ(FDCAN1_IT1_IRQn) != 0U) {
        enabled |= 2U;
    }

    NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
    NVIC_DisableIRQ(FDCAN1_IT1_IRQn);
    __DSB();
    __ISB();
    return enabled;
}

static inline void co_fdcan_irq_unlock(uint32_t enabled)
{
    __DMB();
    if ((enabled & 1U) != 0U) {
        NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    }
    if ((enabled & 2U) != 0U) {
        NVIC_EnableIRQ(FDCAN1_IT1_IRQn);
    }
}

#define CO_LOCK_CAN_SEND(CAN_MODULE) uint32_t co_fdcan_irq_state = co_fdcan_irq_lock()
#define CO_UNLOCK_CAN_SEND(CAN_MODULE) co_fdcan_irq_unlock(co_fdcan_irq_state)

#define CO_LOCK_EMCY(CAN_MODULE) CO_LOCK_CAN_SEND(CAN_MODULE)
#define CO_UNLOCK_EMCY(CAN_MODULE) CO_UNLOCK_CAN_SEND(CAN_MODULE)
#define CO_LOCK_OD(CAN_MODULE)
#define CO_UNLOCK_OD(CAN_MODULE)

#define CO_MemoryBarrier() __DMB()
#define CO_FLAG_READ(rxNew) ((rxNew) != NULL)
#define CO_FLAG_SET(rxNew) do { CO_MemoryBarrier(); (rxNew) = (void*)1L; } while (0)
#define CO_FLAG_CLEAR(rxNew) do { CO_MemoryBarrier(); (rxNew) = NULL; } while (0)

#ifdef __cplusplus
}
#endif


