#ifndef DCDC_CAN_H
#define DCDC_CAN_H

#include "sys_can.h"
#include "vehicle_data.h"

/* Confirmed by the project specification: CAN ID and frame index in byte 0. */
#define DCDC_CAN_ID 0x300U

/* Assumed: standard data frames on LV at the project's 500 kbit/s.
 * TODO: Verify bus, frame format, bitrate and transmit periods on the vehicle.
 */
#define DCDC_CAN_BUS SYS_CAN_LV
#define DCDC_CAN_EXT FALSE

typedef struct {
    uint8_t frame1_layout_verified;
    uint8_t battery_side_power_verified; /* BMS voltage and DCDC current describe the same input. */
    int8_t input_draw_sign; /* +1 for positive draw, -1 for negative draw, 0 if unknown. */
} dcdc_can_config_t;

void dcdc_can_init(const dcdc_can_config_t *config);

/* Dispatcher handler. The route checks the bus and arg is unused. */
void dcdc_can_handle(const sys_canFrame_t *frame, vehicle_data_t *data, uint8_t arg);

/* Call after draining CAN to combine the independently timestamped inputs. */
void dcdc_can_update_aux_power(vehicle_data_t *data, uint32_t now_ms);

#endif /* DCDC_CAN_H */
