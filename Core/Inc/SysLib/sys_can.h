/* CAN1 (LV) and CAN2 (HV) bus. */

#ifndef SYS_CAN_H
#define SYS_CAN_H

#include "defines.h"
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SYS_CAN_LV,
    SYS_CAN_HV,
    SYS_CAN_BUS_COUNT
} sys_canBus_t;

typedef struct {
    uint32_t id;
    uint8_t ext;
    uint8_t dlc;
    uint8_t data[8];
    uint32_t rxTimeMs;
} sys_canFrame_t;

typedef struct {
    sys_canBus_t bus;
    uint32_t id;
    uint8_t ext; /* FALSE: standard ID, TRUE: extended ID. */
} sys_canFilter_t;

#define SYS_CAN_LV_FILTER_CAPACITY 15U
#define SYS_CAN_HV_FILTER_CAPACITY 13U

/* Call once after peripheral initialization. Only listed data frames are
 * admitted to the receive FIFOs, up to the capacity of each bus above.
 */
uint8_t sys_canInit(const sys_canFilter_t *filters, size_t count);
uint8_t sys_canRead(sys_canBus_t bus, sys_canFrame_t *frame);

/* Frames waiting for sys_canRead on this bus, 0 to 31. New frames can arrive after the call. */
uint8_t sys_canPending(sys_canBus_t bus);

uint32_t sys_canDropped(sys_canBus_t bus);

#ifdef __cplusplus
}
#endif

#endif /* SYS_CAN_H */
