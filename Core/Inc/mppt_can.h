#ifndef MPPT_CAN_H
#define MPPT_CAN_H

#include "sys_can.h"
#include "vehicle_data.h"

/* Confirmed: Elmar Solar Race MPPT, CAN ID = base address + message offset.
 * With the default general device ID, base = 0x600 + rotary position * 0x10.
 */
#define MPPT_CAN_DEFAULT_BASE(rotary) (0x600U + (rotary) * 0x10U)

/* Assumption for the installed units: standard 11-bit IDs, as in the Elmar DBC. */
#define MPPT_CAN_EXT FALSE

/* Confirmed broadcast offsets (Elmar Race datasheet, section 8.5):
 * +0x0: Input voltage (bytes 0–3) and input current (bytes 4–7).
 * +0x1: Output voltage (bytes 0–3) and output current (bytes 4–7).
 * +0x2: MOSFET and controller temperatures.
 * +0x3: Auxiliary supply voltages.
 * +0x4: Maximum output voltage and input current.
 * +0x5: Status, error flags, and limit flags.
 * +0x6: Battery-side output voltage and power connector temperature.
 */
enum {
    MPPT_CAN_INPUT = 0x0U,
    MPPT_CAN_OUTPUT = 0x1U,
    MPPT_CAN_STATUS = 0x5U
};

/* Dispatcher handler. arg is the zero-based tracker index. */
void mppt_can_handle(const sys_canFrame_t *frame, vehicle_data_t *data, uint8_t arg);

/* Call after draining CAN and before consuming vehicle data. */
void mppt_can_expire_status(vehicle_data_t *data, uint32_t now_ms);

#endif /* MPPT_CAN_H */
