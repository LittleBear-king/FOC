#ifndef FOC_SPSC_H
#define FOC_SPSC_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdatomic.h>
/* Exactly one producer and one consumer. Caller-owned static storage; no locking.
 * Producer owns write_index and rejected; consumer owns read_index.
 * Neither side touches a slot until acquire/release transfers ownership. */
typedef struct {
    unsigned char *storage;
    size_t item_size;
    uint32_t mask;
    _Atomic uint32_t write_index,read_index,rejected;
} foc_spsc;
bool foc_spsc_init(foc_spsc *q,void *storage,size_t item_size,uint32_t capacity);
bool foc_spsc_push(foc_spsc *q,const void *item);
bool foc_spsc_pop(foc_spsc *q,void *item);
uint32_t foc_spsc_rejected(const foc_spsc *q);
#endif
