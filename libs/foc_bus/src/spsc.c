#include "foc/spsc.h"
#include <string.h>
_Static_assert(sizeof(uint32_t)==4,"32-bit counter required");
bool foc_spsc_init(foc_spsc *q,void *storage,size_t item_size,uint32_t capacity){
    if(!q||!storage||!item_size||capacity<2u||capacity>0x40000000u||
       (capacity&(capacity-1u))||item_size>SIZE_MAX/capacity) return false;
    q->storage=storage;q->item_size=item_size;q->mask=capacity-1u;
    atomic_init(&q->write_index,0);atomic_init(&q->read_index,0);atomic_init(&q->rejected,0);
    return atomic_is_lock_free(&q->write_index)&&atomic_is_lock_free(&q->read_index)&&atomic_is_lock_free(&q->rejected);
}
bool foc_spsc_push(foc_spsc *q,const void *item){
    uint32_t w=atomic_load_explicit(&q->write_index,memory_order_relaxed);
    uint32_t r=atomic_load_explicit(&q->read_index,memory_order_acquire);
    if(w-r>q->mask){
        uint32_t n=atomic_load_explicit(&q->rejected,memory_order_relaxed);
        atomic_store_explicit(&q->rejected,n+1u,memory_order_relaxed);return false;
    }
    memcpy(q->storage+(size_t)(w&q->mask)*q->item_size,item,q->item_size);
    atomic_store_explicit(&q->write_index,w+1u,memory_order_release);return true;
}
bool foc_spsc_pop(foc_spsc *q,void *item){
    uint32_t r=atomic_load_explicit(&q->read_index,memory_order_relaxed);
    uint32_t w=atomic_load_explicit(&q->write_index,memory_order_acquire);
    if(w==r)return false;
    memcpy(item,q->storage+(size_t)(r&q->mask)*q->item_size,q->item_size);
    atomic_store_explicit(&q->read_index,r+1u,memory_order_release);return true;
}
uint32_t foc_spsc_rejected(const foc_spsc *q){return atomic_load_explicit(&q->rejected,memory_order_relaxed);}
