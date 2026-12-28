#include "bms_can.h"

#include <stddef.h>

/* Confirmed by the Orion_CANBUS 2 DBC: unsigned Motorola (big-endian) fields,
 * DLC 8 and a nominal 104 ms period for the three decoded messages.
 * Confirmed project settings: LV CAN is configured for 500 kbit/s and SOC
 * expires after 1,000 ms. The adapter's 576000 baud is its serial link rate.
 * Inferred from the capture: roughly 48 ms between broadcasts if the log
 * timestamps are in milliseconds.
 * TODO: Verify which physical BMS interface is wired to LV and its bitrate.
 * TODO: Verify the timestamp units and resolve the 104 ms versus 48 ms difference.
 */
#define BMS_CAN_DLC 8U
#define BMS_MAX_RAW_SOC 200U

static uint16_t readU16BE(const uint8_t *bytes) {
	return (uint16_t)(((uint16_t)bytes[0] << 8U) | bytes[1]);
}

static void decodePack(const sys_canFrame_t *frame, vehicle_data_t *data) {
	bms_telemetry_t *bms = &data->bms;
	if (frame->dlc != BMS_CAN_DLC) {
		vehicle_data_set_error(&data->battery_soc);
		vehicle_data_set_error(&bms->pack_inst_voltage);
		vehicle_data_set_error(&bms->pack_open_voltage);
		vehicle_data_set_error(&bms->input_supply_voltage);
		return;
	}
	/* Confirmed by the DBC: SOC uses bytes 4–5 at 0.5% per count with zero
	 * offset. The DBC defines no application checksum for 0x003.
	 * Capture replay: bytes 00 BF decode to 95.5%.
	 * TODO: Confirm any sentinel or SOC validity flag and compare against the live
	 * BMS utility. The range check alone enforces 0–100%.
	 */
	const uint16_t raw_soc = readU16BE(&frame->data[4]);
	if (raw_soc <= BMS_MAX_RAW_SOC) {
		vehicle_data_update(&data->battery_soc, raw_soc * 0.5f, frame->rxTimeMs);
	} else {
		vehicle_data_set_error(&data->battery_soc);
	}
	/* Confirmed by the DBC: instantaneous, open and supply voltages use bytes
	 * 0–1, 2–3 and 6–7, respectively, at 0.1 V/count. Only instantaneous voltage
	 * has a +1 V offset.
	 * TODO: Verify that offset on the installed BMS.
	 */
	vehicle_data_update(&bms->pack_inst_voltage, readU16BE(&frame->data[0]) * 0.1f + 1.0f, frame->rxTimeMs);
	vehicle_data_update(&bms->pack_open_voltage, readU16BE(&frame->data[2]) * 0.1f, frame->rxTimeMs);
	vehicle_data_update(&bms->input_supply_voltage, readU16BE(&frame->data[6]) * 0.1f, frame->rxTimeMs);
}

static void decodeCurrent(const sys_canFrame_t *frame, bms_telemetry_t *bms) {
	if (frame->dlc != BMS_CAN_DLC) {
		vehicle_data_set_error(&bms->charge_current_limit);
		vehicle_data_set_error(&bms->discharge_current_limit);
		vehicle_data_set_error(&bms->pack_current);
		vehicle_data_set_error(&bms->pack_resistance);
		return;
	}
	/* Confirmed by the DBC: charge and discharge limits occupy bytes 0–1 and 2–3
	 * at 1 A/count. Pack current is bytes 4–5 at 0.1 A/count, and resistance is
	 * bytes 6–7 at 0.001 ohm/count. All four have zero offset.
	 */
	vehicle_data_update(&bms->charge_current_limit, readU16BE(&frame->data[0]), frame->rxTimeMs);
	vehicle_data_update(&bms->discharge_current_limit, readU16BE(&frame->data[2]), frame->rxTimeMs);
	/* TODO: Verify the signed wire encoding. The DBC is unsigned, while the
	 * operation manual uses negative current for charging. Keep this for diagnostics.
	 */
	vehicle_data_update(&bms->pack_current, readU16BE(&frame->data[4]) * 0.1f, frame->rxTimeMs);
	vehicle_data_update(&bms->pack_resistance, readU16BE(&frame->data[6]) * 0.001f, frame->rxTimeMs);
}

static void decodeStatus(const sys_canFrame_t *frame, bms_telemetry_t *bms) {
	if (frame->dlc != BMS_CAN_DLC) {
		bms->status_valid = FALSE;
		return;
	}
	/* Confirmed by the DBC: relay and current-limit masks are bytes 0–1 and 2–3,
	 * failsafe and DTC flags 1 are bytes 4 and 5, and DTC flags 2 are bytes 6–7.
	 * TODO: Verify the bit meanings, especially the current sensor fault that
	 * invalidates SOC. Keep these as raw masks until the meanings are verified.
	 */
	bms->relay_state = readU16BE(&frame->data[0]);
	bms->current_limits_status = readU16BE(&frame->data[2]);
	bms->failsafe_statuses = frame->data[4];
	bms->dtc_flags_1 = frame->data[5];
	bms->dtc_flags_2 = readU16BE(&frame->data[6]);
	bms->status_rx_time_ms = frame->rxTimeMs;
	bms->status_valid = TRUE;
}

void bms_can_handle(const sys_canFrame_t *frame, vehicle_data_t *data, uint8_t arg) {
	(void)arg;
	if (frame == NULL || data == NULL || frame->ext != FALSE) {
		return;
	}
	switch (frame->id) {
	case BMS_CAN_PACK_ID:
		decodePack(frame, data);
		break;
	case BMS_CAN_CURRENT_ID:
		decodeCurrent(frame, &data->bms);
		break;
	case BMS_CAN_STATUS_ID:
		decodeStatus(frame, &data->bms);
		break;
	default:
		break;
	}
}
