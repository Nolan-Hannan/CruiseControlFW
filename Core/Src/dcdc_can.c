#include "dcdc_can.h"

#include <math.h>

/* Confirmed: currents are signed, big-endian milliamps (0.001 A/count).
 * Inferred: both frames have DLC 8 and the current offset is zero.
 * TODO: Verify DLC, offset, and invalid measurement sentinel values.
 */
#define DCDC_DLC 8U

static dcdc_can_config_t settings;

void dcdc_can_init(const dcdc_can_config_t *config) {
	settings = config != NULL ? *config : (dcdc_can_config_t){0};
	settings.battery_side_power_verified = settings.battery_side_power_verified &&
	                                      (settings.input_draw_sign == 1 || settings.input_draw_sign == -1);
}

static void updateCurrent(data_point_t *point, const sys_canFrame_t *frame, uint8_t offset) {
	const uint16_t raw = (uint16_t)(((uint16_t)frame->data[offset] << 8U) | frame->data[offset + 1U]);
	const int32_t current_ma = raw < 0x8000U ? (int32_t)raw : (int32_t)raw - 65536;
	vehicle_data_update(point, current_ma * 0.001f, frame->rxTimeMs);
}

static void rejectFrame0(vehicle_data_t *data) {
	vehicle_data_set_error(&data->dcdc.input_current);
	vehicle_data_set_error(&data->dcdc.can_current);
	vehicle_data_set_error(&data->dcdc.load1_current);
	vehicle_data_set_error(&data->aux_power);
}

static void rejectFrame1(dcdc_telemetry_t *dcdc) {
	vehicle_data_set_error(&dcdc->load2_current);
	vehicle_data_set_error(&dcdc->load3_current);
	vehicle_data_set_error(&dcdc->load4_current);
}

static void decodeFrame0(const sys_canFrame_t *frame, vehicle_data_t *data) {
	dcdc_telemetry_t *dcdc = &data->dcdc;
	if (frame->dlc != DCDC_DLC) {
		dcdc->alarm_flags_valid = FALSE;
		rejectFrame0(data);
		return;
	}
	/* Confirmed: byte 7 contains alarm flags and any set bit reports an error.
	 * TODO: Verify individual bit meanings and whether they also affect Frame 1.
	 * Until then an alarm blocks Frame 0 measurements and auxiliary power.
	 */
	dcdc->alarm_flags = frame->data[7];
	dcdc->alarm_rx_time_ms = frame->rxTimeMs;
	dcdc->alarm_flags_valid = TRUE;
	if (dcdc->alarm_flags != 0U) {
		rejectFrame0(data);
		return;
	}
	/* Confirmed: bytes 1–2 are input, 3–4 are CAN, and 5–6 are Load 1 current. */
	updateCurrent(&dcdc->input_current, frame, 1U);
	updateCurrent(&dcdc->can_current, frame, 3U);
	updateCurrent(&dcdc->load1_current, frame, 5U);
}

static void decodeFrame1(const sys_canFrame_t *frame, dcdc_telemetry_t *dcdc) {
	if (frame->dlc != DCDC_DLC || !settings.frame1_layout_verified) {
		rejectFrame1(dcdc);
		return;
	}
	/* Inferred: Loads 2, 3 and 4 follow the current offsets in Frame 0.
	 * TODO: Confirm those offsets and the purpose of byte 7 before enabling.
	 */
	updateCurrent(&dcdc->load2_current, frame, 1U);
	updateCurrent(&dcdc->load3_current, frame, 3U);
	updateCurrent(&dcdc->load4_current, frame, 5U);
}

void dcdc_can_handle(const sys_canFrame_t *frame, vehicle_data_t *data, uint8_t arg) {
	(void)arg;
	if (frame == NULL || data == NULL || frame->id != DCDC_CAN_ID || frame->ext != DCDC_CAN_EXT) {
		return;
	}
	if (frame->dlc == 0U) {
		/* No index is available to identify the affected measurements. */
		data->dcdc.alarm_flags_valid = FALSE;
		rejectFrame0(data);
		rejectFrame1(&data->dcdc);
		return;
	}
	switch (frame->data[0]) {
	case 0U:
		decodeFrame0(frame, data);
		break;
	case 1U:
		decodeFrame1(frame, &data->dcdc);
		break;
	default:
		break;
	}
}

void dcdc_can_update_aux_power(vehicle_data_t *data, uint32_t now_ms) {
	if (data == NULL) {
		return;
	}
	const data_point_t *current = &data->dcdc.input_current;
	const data_point_t *voltage = &data->bms.pack_inst_voltage;
	if (!settings.battery_side_power_verified || !current->source_healthy || !voltage->source_healthy) {
		vehicle_data_set_error(&data->aux_power);
		return;
	}
	/* TODO: Verify that BMS pack voltage, including its DBC offset, represents
	 * the converter's input voltage. Verify input and output voltages, total
	 * input current and its sign before enabling P_aux = V_input * I_input.
	 * Load currents are diagnostics and do not enter this calculation.
	 */
	if (!data_point_valid(current, now_ms) || !data_point_valid(voltage, now_ms)) {
		return; /* The previous result expires with its oldest input. */
	}
	const float amps = current->value * settings.input_draw_sign;
	const float watts = voltage->value * amps;
	if (voltage->value <= 0.0f || amps < 0.0f || !isfinite(watts)) {
		vehicle_data_set_error(&data->aux_power);
		return;
	}
	/* Confirmed freshness limit: 1,000 ms for each input. Comparing unsigned
	 * ages, rather than timestamp values, also finds the oldest across rollover.
	 */
	const uint32_t input_time_ms = (uint32_t)(now_ms - current->last_updated_ms) >=
	                              (uint32_t)(now_ms - voltage->last_updated_ms) ?
	                              current->last_updated_ms : voltage->last_updated_ms;
	vehicle_data_update(&data->aux_power, watts, input_time_ms);
}
