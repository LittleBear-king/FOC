#pragma once

#include <stdint.h>

#include <Platform/product_config.h>

#ifdef __cplusplus
extern "C" {
#endif

#if ODRIVE_G4_ENABLE_CANOPEN_NODE
extern volatile uint32_t odrv_canopen_status;
extern volatile uint32_t odrv_canopen_last_error;
extern volatile uint32_t odrv_canopen_rx_count;
extern volatile uint32_t odrv_canopen_tx_count;
extern volatile uint32_t odrv_canopen_nmt_state;
extern volatile uint32_t odrv_canopen_bridge_count;
extern volatile uint32_t odrv_canopen_bridge_controlword;
extern volatile uint32_t odrv_canopen_bridge_statusword;
extern volatile int32_t odrv_canopen_bridge_mode;
extern volatile int32_t odrv_canopen_bridge_target_position;
extern volatile int32_t odrv_canopen_bridge_target_velocity;
extern volatile int32_t odrv_canopen_bridge_target_torque;

void odrive_canopen_node_start(void);
#else
static inline void odrive_canopen_node_start(void) {}
#endif

#ifdef __cplusplus
}
#endif


