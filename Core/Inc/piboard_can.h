#ifndef PIBOARD_CAN_H
#define PIBOARD_CAN_H

#include "sys_can.h"
#include "vehicle_data.h"

/* Proposed by the project specification. TODO: Verify against PiBoard traffic. */
#define PIBOARD_CAN_GPS_ID  0x301U
#define PIBOARD_CAN_WIND_ID 0x302U

/* Assumed bus and format: LV at the project's 500 kbit/s, standard IDs.
 * TODO: Confirm the sender's interface, bitrate, frame format and periods.
 */
#define PIBOARD_CAN_BUS SYS_CAN_LV
#define PIBOARD_CAN_EXT FALSE

typedef enum {
    PIBOARD_CAN_ORDER_UNKNOWN = 0,
    PIBOARD_CAN_ORDER_LITTLE_ENDIAN,
    PIBOARD_CAN_ORDER_BIG_ENDIAN
} piboard_can_byte_order_t;

typedef struct {
    struct {
        uint8_t verified; /* Requires confirmed transport, layout, and UTC time. */
        piboard_can_byte_order_t year_order;
        int16_t valid_fix_code; /* Exact byte value; -1 until confirmed. */
        uint32_t max_sync_age_ms;
    } gps;
    struct {
        uint8_t verified; /* Requires confirmed transport and signed longitudinal true wind. */
        piboard_can_byte_order_t float_order; /* Supported encoding is IEEE 754 binary32. */
        uint8_t dlc;
        uint8_t fault_byte;
        int16_t healthy_code; /* Exact byte value; -1 until confirmed. */
        float scale_to_mps;   /* Include sign conversion so positive means headwind. */
        float offset_mps;
    } wind;
} piboard_can_config_t;

/* Call at startup. Unverified or incomplete settings leave the stream disabled. */
void piboard_can_init(const piboard_can_config_t *config);

/* Dispatcher handlers. The route checks the bus and arg is unused. */
void piboard_can_handle_gps(const sys_canFrame_t *frame, vehicle_data_t *data, uint8_t arg);
void piboard_can_handle_wind(const sys_canFrame_t *frame, vehicle_data_t *data, uint8_t arg);

#endif /* PIBOARD_CAN_H */
