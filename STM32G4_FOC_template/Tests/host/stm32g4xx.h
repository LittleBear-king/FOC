#ifndef TEST_STM32G4XX_H
#define TEST_STM32G4XX_H

#include <stdint.h>

typedef struct
{
    volatile uint32_t CTRL;
    volatile uint32_t CYCCNT;
} DWT_Type;

typedef struct
{
    volatile uint32_t DEMCR;
} CoreDebug_Type;

extern DWT_Type g_test_dwt;
extern CoreDebug_Type g_test_core_debug;
extern uint32_t SystemCoreClock;

#define DWT (&g_test_dwt)
#define CoreDebug (&g_test_core_debug)
#define CoreDebug_DEMCR_TRCENA_Msk (1UL << 24)
#define DWT_CTRL_CYCCNTENA_Msk     (1UL << 0)

#endif /* TEST_STM32G4XX_H */
