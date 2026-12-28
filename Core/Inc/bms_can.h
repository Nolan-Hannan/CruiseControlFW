#ifndef BMS_CAN_H
#define BMS_CAN_H

#include "sys_can.h"
#include "vehicle_data.h"

/* Confirmed by the Orion_CANBUS 2 DBC: these are standard 11-bit data frames.
 * Confirmed project bus: SYS_CAN_LV.
 */
#define BMS_CAN_STATUS_ID  0x001U
#define BMS_CAN_CURRENT_ID 0x002U
#define BMS_CAN_PACK_ID    0x003U

/* Dispatcher handler. The route selects SYS_CAN_LV and arg is unused. */
void bms_can_handle(const sys_canFrame_t *frame, vehicle_data_t *data, uint8_t arg);

#endif /* BMS_CAN_H */
