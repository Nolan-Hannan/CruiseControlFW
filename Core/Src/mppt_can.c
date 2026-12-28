#include "mppt_can.h"

#include <float.h>
#include <math.h>
#include <string.h>

/* Confirmed: 4-byte FLOAT fields in volts, amperes, and degrees Celsius.
 * Assumptions for the installed units: 8-byte frames and signed IEEE 754
 * binary32 with scale 1.0 and offset 0.0, as described by the Elmar DBC.
 * TODO: Verify the wire byte order on the installed MPPTs. The published Elmar
 * DBC uses little-endian fields, which this decoder uses pending that check.
 * https://docs.prohelion.com/Solar_Charge_Controllers/DBC.html
 */
#define MPPT_CAN_DLC 8U
_Static_assert(sizeof(float) == sizeof(uint32_t) && FLT_RADIX == 2 &&
               FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
               "MPPT decoding requires binary32 floats");

/* TODO: Verify which sign the installed MPPT reports when supplying the pack.
 * Select +1 for positive current into the pack or -1 for negative current
 * into the pack. 0 permits telemetry decoding and keeps solar power invalid.
 */
#ifndef MPPT_CAN_OUTPUT_CURRENT_SIGN
#define MPPT_CAN_OUTPUT_CURRENT_SIGN 0
#endif

#if MPPT_CAN_OUTPUT_CURRENT_SIGN < -1 || MPPT_CAN_OUTPUT_CURRENT_SIGN > 1
#error "MPPT_CAN_OUTPUT_CURRENT_SIGN must be -1, 0, or 1"
#endif

/* Confirmed: UINT8 status and mode fields, with error flags in byte 3,
 * limit flags in byte 4 and mode in byte 5 (0 = standby, 1 = on).
 * Confirmed: datasheet bit 7 means LSB and bit 0 means MSB. Preserve the
 * raw bytes. A nonzero error byte blocks power; limit flags are diagnostic.
 */
#define MPPT_STATUS_ERROR_BYTE 3U
#define MPPT_STATUS_LIMIT_BYTE 4U
#define MPPT_STATUS_MODE_BYTE  5U
#define MPPT_MODE_STANDBY      0U
#define MPPT_MODE_ON           1U

static float readFloatLE(const uint8_t *bytes) {
	const uint32_t bits = (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8U) |
	                      ((uint32_t)bytes[2] << 16U) | ((uint32_t)bytes[3] << 24U);
	float value;
	memcpy(&value, &bits, sizeof(value));
	return value;
}

static uint8_t updateMeasurements(const sys_canFrame_t *frame, uint8_t valid_frame,
                                   data_point_t *voltage, data_point_t *current) {
	if (valid_frame) {
		const float volts = readFloatLE(frame->data);
		const float amps = readFloatLE(&frame->data[4]);
		/* TODO: Ask Elmar about finite invalid-value codes and measurement ranges
		 * for the installed variant. Reject non-finite values and negative voltage.
		 */
		if (isfinite(volts) && volts >= 0.0f && isfinite(amps)) {
			vehicle_data_update(voltage, volts, frame->rxTimeMs);
			vehicle_data_update(current, amps, frame->rxTimeMs);
			return TRUE;
		}
	}
	vehicle_data_set_error(voltage);
	vehicle_data_set_error(current);
	return FALSE;
}

static uint8_t statusAllowsPower(const mppt_telemetry_t *mppt, uint32_t now_ms) {
	return mppt->status_valid && mppt->mode == MPPT_MODE_ON && mppt->error_flags == 0U &&
	       (uint32_t)(now_ms - mppt->status_rx_time_ms) <= VEHICLE_DATA_AGE_MPPT_MS;
}

static data_point_t *powerPoint(vehicle_data_t *data, uint8_t index) {
	data_point_t *const power[] = {&data->mppt1_power, &data->mppt2_power, &data->mppt3_power};
	return power[index];
}

void mppt_can_handle(const sys_canFrame_t *frame, vehicle_data_t *data, uint8_t arg) {
	if (data == NULL || frame == NULL || arg >= VEHICLE_DATA_MPPT_COUNT) {
		return;
	}
	mppt_telemetry_t *mppt = &data->mppt[arg];
	const uint8_t valid_frame = frame->ext == MPPT_CAN_EXT && frame->id <= 0x7FFU &&
	                            frame->dlc == MPPT_CAN_DLC;
	const uint8_t offset = (uint8_t)(frame->id & 0xFU);

	switch (offset) {
	case MPPT_CAN_INPUT:
		(void)updateMeasurements(frame, valid_frame, &mppt->input_voltage, &mppt->input_current);
		break;
	case MPPT_CAN_OUTPUT: {
		data_point_t *power = powerPoint(data, arg);
		if (updateMeasurements(frame, valid_frame, &mppt->output_voltage, &mppt->output_current) &&
		    MPPT_CAN_OUTPUT_CURRENT_SIGN != 0 && statusAllowsPower(mppt, frame->rxTimeMs)) {
			/* Confirmed project calculation: solar power = Vout * Iout in watts. */
			const float amps = mppt->output_current.value * MPPT_CAN_OUTPUT_CURRENT_SIGN;
			const float watts = mppt->output_voltage.value * amps;
			if (amps >= 0.0f && isfinite(watts)) {
				vehicle_data_update(power, watts, frame->rxTimeMs);
				break;
			}
		}
		vehicle_data_set_error(power);
		break;
	}
	case MPPT_CAN_STATUS: {
		/* After a fault or status timeout, require another output sample. */
		const uint8_t previous_status_ok = statusAllowsPower(mppt, frame->rxTimeMs);
		mppt->status_valid = FALSE;
		if (valid_frame) {
			mppt->error_flags = frame->data[MPPT_STATUS_ERROR_BYTE];
			mppt->limit_flags = frame->data[MPPT_STATUS_LIMIT_BYTE];
			mppt->mode = frame->data[MPPT_STATUS_MODE_BYTE];
			mppt->status_rx_time_ms = frame->rxTimeMs;
			mppt->status_valid = mppt->mode == MPPT_MODE_STANDBY || mppt->mode == MPPT_MODE_ON;
		}
		if (!previous_status_ok || !statusAllowsPower(mppt, frame->rxTimeMs)) {
			vehicle_data_set_error(powerPoint(data, arg));
		}
		break;
	}
	default:
		break;
	}
}

void mppt_can_expire_status(vehicle_data_t *data, uint32_t now_ms) {
	for (uint8_t i = 0U; i < VEHICLE_DATA_MPPT_COUNT; i++) {
		mppt_telemetry_t *mppt = &data->mppt[i];
		if (mppt->status_valid &&
		    (uint32_t)(now_ms - mppt->status_rx_time_ms) > VEHICLE_DATA_AGE_MPPT_MS) {
			mppt->status_valid = FALSE;
			vehicle_data_set_error(powerPoint(data, i));
		}
	}
}
