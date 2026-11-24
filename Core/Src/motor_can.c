#include "motor_can.h"

#include <math.h>
#include <stddef.h>

/* Confirmed by Kelly KLS Broadcast CAN Protocol 1.1: measurements are
 * little-endian. Bytes 0–1 are speed (1 RPM/count), 2–3 are current
 * (0.1 A/count), 4–5 are battery voltage (0.1 V/count), and 6–7 are the fault
 * mask. Speed, current and voltage all have zero offset.
 * Inferred from the layouts and formulas: both frames have DLC 8 and
 * numerical fields are unsigned before applying scale and offset.
 * TODO: Verify protocol compatibility against the installed model and firmware.
 * TODO: Verify invalid/sentinel values beyond the documented ranges.
 */
#define MOTOR_DLC 8U
#define MOTOR_MAX_RPM 6000U /* Confirmed upper bound; the lower bound is zero. */
#define MOTOR_MAX_CURRENT_RAW 4000U /* 400.0 A */
#define MOTOR_MAX_VOLTAGE_RAW 1800U /* 180.0 V */

/* Confirmed fault bits: 0 identification, 1 overvoltage, 2 undervoltage,
 * 4 stall, 5 internal voltage, 6 controller overheat, 7 power-up throttle,
 * 9 internal reset, 10 throttle circuit, 11 angle sensor, 14 motor overheat,
 * 15 Hall galvanometer (KLS-8080I). Bits 3, 8, 12 and 13 are reserved.
 */
#define MOTOR_RESERVED_FAULT_BITS ((1U << 3U) | (1U << 8U) | (1U << 12U) | (1U << 13U))

static float speed_mps_per_rpm;
static uint8_t speed_fault_pending;

void motor_can_init(float wheel_circumference_m, float motor_revs_per_wheel_rev) {
	speed_mps_per_rpm = 0.0f;
	speed_fault_pending = FALSE;
	if (!isfinite(wheel_circumference_m) || wheel_circumference_m <= 0.0f ||
	    !isfinite(motor_revs_per_wheel_rev) || motor_revs_per_wheel_rev <= 0.0f) {
		return;
	}
	/* Mechanical RPM / 60 / gear ratio gives wheel revolutions per second. */
	const float factor = (wheel_circumference_m / 60.0f) / motor_revs_per_wheel_rev;
	if (isfinite(factor * MOTOR_MAX_RPM) && factor > 0.0f) {
		speed_mps_per_rpm = factor;
	}
}

static uint16_t readU16LE(const uint8_t *bytes) {
	return (uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8U));
}

static void rejectMeasurements(vehicle_data_t *data) {
	vehicle_data_set_error(&data->motor.motor_rpm);
	vehicle_data_set_error(&data->motor.motor_current);
	vehicle_data_set_error(&data->motor.battery_voltage);
	vehicle_data_set_error(&data->current_speed);
	speed_fault_pending = TRUE;
}

static void decodeMeasurements(const sys_canFrame_t *frame, vehicle_data_t *data) {
	motor_telemetry_t *motor = &data->motor;
	if (frame->dlc != MOTOR_DLC) {
		motor->fault_flags_valid = FALSE;
		rejectMeasurements(data);
		return;
	}
	const uint16_t rpm = readU16LE(&frame->data[0]);
	const uint16_t current = readU16LE(&frame->data[2]);
	const uint16_t voltage = readU16LE(&frame->data[4]);
	const uint16_t faults = readU16LE(&frame->data[6]);
	motor->fault_flags = faults;
	motor->fault_flags_valid = TRUE;
	motor->fault_rx_time_ms = frame->rxTimeMs;
	if (rpm > MOTOR_MAX_RPM || current > MOTOR_MAX_CURRENT_RAW || voltage > MOTOR_MAX_VOLTAGE_RAW ||
	    (faults & ~MOTOR_RESERVED_FAULT_BITS) != 0U) {
		rejectMeasurements(data);
		return;
	}
	vehicle_data_update(&motor->motor_rpm, (float)rpm, frame->rxTimeMs);
	/* TODO: Confirm phase vs battery-side current and sign/regen encoding.
	 * Keep the documented magnitude as telemetry. Battery power needs a
	 * confirmed battery-side current and sign convention.
	 */
	vehicle_data_update(&motor->motor_current, current / 10.0f, frame->rxTimeMs);
	vehicle_data_update(&motor->battery_voltage, voltage / 10.0f, frame->rxTimeMs);
	/* RPM is a magnitude. The existing GPIO direction interlock gates cruise. */
	if (speed_mps_per_rpm > 0.0f) {
		vehicle_data_update(&data->current_speed, rpm * speed_mps_per_rpm, frame->rxTimeMs);
	}
}

static void decodeStatus(const sys_canFrame_t *frame, motor_telemetry_t *motor) {
	if (frame->dlc != MOTOR_DLC) {
		motor->status_valid = FALSE;
		vehicle_data_set_error(&motor->throttle_voltage);
		vehicle_data_set_error(&motor->controller_temperature);
		vehicle_data_set_error(&motor->motor_temperature);
		return;
	}
	/* Confirmed: byte 0 maps 0–255 to 0–5 V; byte 1 is controller temperature
	 * at 1 C/count with a -40 C offset. Inferred: the throttle mapping is linear.
	 */
	vehicle_data_update(&motor->throttle_voltage, frame->data[0] * (5.0f / 255.0f), frame->rxTimeMs);
	vehicle_data_update(&motor->controller_temperature, (float)frame->data[1] - 40.0f, frame->rxTimeMs);
	/* Inferred: motor temperature is byte 2 minus 30 C, based on the table.
	 * TODO: Verify this conversion because the formula names the controller field.
	 */
	vehicle_data_update(&motor->motor_temperature, (float)frame->data[2] - 30.0f, frame->rxTimeMs);
	/* Confirmed: byte 4 bits 0–1 encode commanded direction and bits 2–3 encode
	 * feedback. Codes 0, 1, 2 and 3 mean neutral/stationary, forward, reverse and reserved.
	 */
	motor->commanded_direction = frame->data[4] & 0x03U;
	motor->actual_direction = (frame->data[4] >> 2U) & 0x03U;
	/* Confirmed: byte 5 bits 0–7 are Hall A, Hall B, Hall C, brake, reverse,
	 * forward, foot and boost. Bytes 3 and 6–7 of the status frame are reserved.
	 * TODO: Confirm polarity before interpreting any bit as an active input.
	 */
	motor->switch_flags = frame->data[5];
	motor->status_valid = motor->commanded_direction != 3U && motor->actual_direction != 3U;
	if (motor->status_valid) {
		motor->status_rx_time_ms = frame->rxTimeMs;
	}
}

void motor_can_handle(const sys_canFrame_t *frame, vehicle_data_t *data, uint8_t arg) {
	(void)arg;
	if (frame == NULL || data == NULL || frame->ext != TRUE) {
		return;
	}
	if (frame->id == MOTOR_CAN_MEASUREMENTS_ID) {
		decodeMeasurements(frame, data);
	} else if (frame->id == MOTOR_CAN_STATUS_ID) {
		decodeStatus(frame, &data->motor);
	}
}

void motor_can_apply_speed_fault(vehicle_data_t *data) {
	if (speed_fault_pending) {
		vehicle_data_set_error(&data->current_speed);
		speed_fault_pending = FALSE;
	}
}
