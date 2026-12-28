#ifndef MOTOR_CAN_H
#define MOTOR_CAN_H

#include "sys_can.h"
#include "vehicle_data.h"

/* Confirmed by Kelly KLS Broadcast CAN Protocol 1.1: CAN 2.0B / J1939 framing,
 * 29-bit IDs, 250 kbit/s, and a 50 ms broadcast period for each message.
 * Confirmed project bus: SYS_CAN_HV (CAN2), configured for 250 kbit/s.
 */
#define MOTOR_CAN_MEASUREMENTS_ID 0x0CF11E05U
#define MOTOR_CAN_STATUS_ID       0x0CF11F05U

/* Use measured tire rolling circumference and motor revolutions per wheel
 * revolution. Missing or invalid calibration leaves vehicle speed invalid.
 */
void motor_can_init(float wheel_circumference_m, float motor_revs_per_wheel_rev);

/* Dispatcher handler for both motor controller IDs on SYS_CAN_HV. arg is unused. */
void motor_can_handle(const sys_canFrame_t *frame, vehicle_data_t *data, uint8_t arg);

/* After draining CAN, invalidate speed if any rejected measurement or fault
 * arrived in this batch, even if a later frame in the same batch was good.
 */
void motor_can_apply_speed_fault(vehicle_data_t *data);

#endif /* MOTOR_CAN_H */
