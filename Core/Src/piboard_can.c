#include "piboard_can.h"
#include "sys_time.h"

#include <float.h>
#include <math.h>
#include <string.h>

/* Proposed GPS layout: year in bytes 0–1, month/day/hour/minute/second in
 * bytes 2–6, and fix flag in byte 7.
 * TODO: Verify year order, fix encoding, UTC, transmit period and sync timeout.
 * TODO: Verify leap-second handling. The existing UTC helper rejects second 60.
 */
#define PIBOARD_GPS_DLC 8U

/* Proposed wind layout: float32 at bytes 0–3 and a one-byte fault flag.
 * TODO: Verify DLC, IEEE 754 encoding and byte order, fault location and codes,
 * units, scaling, offset, sign, and any invalid sentinels before enabling.
 * TODO: Confirm the value is true wind along the direction of travel. Apparent
 * wind or unsigned wind magnitude would need a different conversion.
 */
#define PIBOARD_WIND_FLOAT_BYTES 4U
_Static_assert(sizeof(float) == sizeof(uint32_t) && FLT_RADIX == 2 &&
               FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
               "PiBoard wind decoding requires binary32 floats");

static piboard_can_config_t settings;

static uint8_t byteOrderKnown(piboard_can_byte_order_t order) {
	return order == PIBOARD_CAN_ORDER_LITTLE_ENDIAN || order == PIBOARD_CAN_ORDER_BIG_ENDIAN;
}

static uint8_t byteCodeKnown(int16_t code) {
	return code >= 0 && code <= UINT8_MAX;
}

void piboard_can_init(const piboard_can_config_t *config) {
	settings = config != NULL ? *config : (piboard_can_config_t){0};
	settings.gps.verified = settings.gps.verified && byteOrderKnown(settings.gps.year_order) &&
	                        byteCodeKnown(settings.gps.valid_fix_code) && settings.gps.max_sync_age_ms != 0U;
	settings.wind.verified = settings.wind.verified && byteOrderKnown(settings.wind.float_order) &&
	                         settings.wind.dlc <= 8U && settings.wind.fault_byte >= PIBOARD_WIND_FLOAT_BYTES &&
	                         settings.wind.fault_byte < settings.wind.dlc && byteCodeKnown(settings.wind.healthy_code) &&
	                         isfinite(settings.wind.scale_to_mps) && settings.wind.scale_to_mps != 0.0f &&
	                         isfinite(settings.wind.offset_mps);
}

void piboard_can_handle_gps(const sys_canFrame_t *frame, vehicle_data_t *data, uint8_t arg) {
	(void)data;
	(void)arg;
	if (frame == NULL || frame->id != PIBOARD_CAN_GPS_ID || frame->ext != PIBOARD_CAN_EXT) {
		return;
	}
	if (!settings.gps.verified || frame->dlc != PIBOARD_GPS_DLC ||
	    frame->data[7] != (uint8_t)settings.gps.valid_fix_code) {
		sys_wallClockSetError(&wall_clock);
		return;
	}
	const uint8_t msb = settings.gps.year_order == PIBOARD_CAN_ORDER_BIG_ENDIAN ? 0U : 1U;
	const world_time_t time = {
		.year = (uint16_t)(((uint16_t)frame->data[msb] << 8U) | frame->data[1U - msb]),
		.month = frame->data[2],
		.day = frame->data[3],
		.hours = frame->data[4],
		.min = frame->data[5],
		.sec = frame->data[6]
	};
	/* The wall clock checks the entire calendar date, including leap years. */
	if (sys_wallClockSet(&wall_clock, &time, frame->rxTimeMs)) {
		wall_clock.max_age_ms = settings.gps.max_sync_age_ms;
	} else {
		sys_wallClockSetError(&wall_clock);
	}
}

static float readWindFloat(const uint8_t *bytes) {
	uint32_t bits = 0U;
	for (uint8_t i = 0U; i < PIBOARD_WIND_FLOAT_BYTES; i++) {
		const uint8_t index = settings.wind.float_order == PIBOARD_CAN_ORDER_BIG_ENDIAN ? i : 3U - i;
		bits = (bits << 8U) | bytes[index];
	}
	float value;
	memcpy(&value, &bits, sizeof(value));
	return value;
}

void piboard_can_handle_wind(const sys_canFrame_t *frame, vehicle_data_t *data, uint8_t arg) {
	(void)arg;
	if (frame == NULL || data == NULL || frame->id != PIBOARD_CAN_WIND_ID || frame->ext != PIBOARD_CAN_EXT) {
		return;
	}
	if (settings.wind.verified && frame->dlc == settings.wind.dlc &&
	    frame->data[settings.wind.fault_byte] == (uint8_t)settings.wind.healthy_code) {
		const float raw = readWindFloat(frame->data);
		if (isfinite(raw)) {
			const float wind_mps = raw * settings.wind.scale_to_mps + settings.wind.offset_mps;
			if (isfinite(wind_mps)) {
				/* Confirmed firmware requirement: 1,000 ms age, measured from reception. */
				vehicle_data_update(&data->wind_speed, wind_mps, frame->rxTimeMs);
				return;
			}
		}
	}
	vehicle_data_set_error(&data->wind_speed);
}
