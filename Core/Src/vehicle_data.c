/* Measured inputs shared by cruise control and the power optimizer, each with health and age. */

#include "vehicle_data.h"
#include <stddef.h>

static void initPoint(data_point_t *p, uint16_t maxAgeMs) {
	p->value = 0.0f;
	p->source_healthy = FALSE;
	p->max_age_ms = maxAgeMs;
	p->last_updated_ms = 0U;
}

void vehicle_data_init(vehicle_data_t *d) {
	if (d == NULL) {
		return;
	}
	initPoint(&d->current_speed, VEHICLE_DATA_AGE_SPEED_MS);
	initPoint(&d->battery_soc, VEHICLE_DATA_AGE_SOC_MS);
	initPoint(&d->mppt1_power, VEHICLE_DATA_AGE_MPPT_MS);
	initPoint(&d->mppt2_power, VEHICLE_DATA_AGE_MPPT_MS);
	initPoint(&d->mppt3_power, VEHICLE_DATA_AGE_MPPT_MS);
	initPoint(&d->aux_power, VEHICLE_DATA_AGE_AUX_MS);
	initPoint(&d->gradient, VEHICLE_DATA_AGE_GRADIENT_MS);
	initPoint(&d->wind_speed, VEHICLE_DATA_AGE_WIND_MS);
	for (size_t i = 0U; i < VEHICLE_DATA_MPPT_COUNT; i++) {
		mppt_telemetry_t *mppt = &d->mppt[i];
		*mppt = (mppt_telemetry_t){0};
		initPoint(&mppt->input_voltage, VEHICLE_DATA_AGE_MPPT_MS);
		initPoint(&mppt->input_current, VEHICLE_DATA_AGE_MPPT_MS);
		initPoint(&mppt->output_voltage, VEHICLE_DATA_AGE_MPPT_MS);
		initPoint(&mppt->output_current, VEHICLE_DATA_AGE_MPPT_MS);
	}
	d->motor = (motor_telemetry_t){0};
	initPoint(&d->motor.motor_rpm, VEHICLE_DATA_AGE_SPEED_MS);
	initPoint(&d->motor.motor_current, VEHICLE_DATA_AGE_MOTOR_MS);
	initPoint(&d->motor.battery_voltage, VEHICLE_DATA_AGE_MOTOR_MS);
	initPoint(&d->motor.throttle_voltage, VEHICLE_DATA_AGE_MOTOR_MS);
	initPoint(&d->motor.controller_temperature, VEHICLE_DATA_AGE_MOTOR_MS);
	initPoint(&d->motor.motor_temperature, VEHICLE_DATA_AGE_MOTOR_MS);
	d->bms = (bms_telemetry_t){0};
	initPoint(&d->bms.pack_inst_voltage, VEHICLE_DATA_AGE_BMS_MS);
	initPoint(&d->bms.pack_open_voltage, VEHICLE_DATA_AGE_BMS_MS);
	initPoint(&d->bms.input_supply_voltage, VEHICLE_DATA_AGE_BMS_MS);
	initPoint(&d->bms.charge_current_limit, VEHICLE_DATA_AGE_BMS_MS);
	initPoint(&d->bms.discharge_current_limit, VEHICLE_DATA_AGE_BMS_MS);
	initPoint(&d->bms.pack_current, VEHICLE_DATA_AGE_BMS_MS);
	initPoint(&d->bms.pack_resistance, VEHICLE_DATA_AGE_BMS_MS);
	d->dcdc = (dcdc_telemetry_t){0};
	initPoint(&d->dcdc.input_current, VEHICLE_DATA_AGE_AUX_MS);
	initPoint(&d->dcdc.can_current, VEHICLE_DATA_AGE_AUX_MS);
	initPoint(&d->dcdc.load1_current, VEHICLE_DATA_AGE_AUX_MS);
	initPoint(&d->dcdc.load2_current, VEHICLE_DATA_AGE_AUX_MS);
	initPoint(&d->dcdc.load3_current, VEHICLE_DATA_AGE_AUX_MS);
	initPoint(&d->dcdc.load4_current, VEHICLE_DATA_AGE_AUX_MS);
}

void vehicle_data_update(data_point_t *p, float value, uint32_t time_ms) {
	if (p == NULL) {
		return;
	}
	p->value = value;
	p->last_updated_ms = time_ms;
	p->source_healthy = TRUE;
}

void vehicle_data_set_error(data_point_t *p) {
	if (p != NULL) {
		p->source_healthy = FALSE;
	}
}

uint8_t data_point_valid(const data_point_t *p, uint32_t now_ms) {
	if (p == NULL || !p->source_healthy) {
		return FALSE;
	}
	/* Unsigned subtraction handles the millisecond counter wrapping. */
	return ((uint32_t)(now_ms - p->last_updated_ms) <= p->max_age_ms) ? TRUE : FALSE;
}

uint8_t validate_cc_data(const vehicle_data_t *d, uint32_t now_ms) {
	return (d != NULL && data_point_valid(&d->current_speed, now_ms)) ? TRUE : FALSE;
}

uint8_t vehicle_data_soc_allows_power_opt(const vehicle_data_t *d, uint32_t now_ms) {
	return d != NULL && data_point_valid(&d->battery_soc, now_ms) &&
	       d->battery_soc.value > VEHICLE_DATA_PO_SOC_FLOOR_PERCENT && d->battery_soc.value <= 100.0f;
}

uint8_t validate_po_data(const vehicle_data_t *d, uint32_t now_ms) {
	if (d == NULL) {
		return FALSE;
	}
	return (data_point_valid(&d->current_speed, now_ms) &&
	        data_point_valid(&d->battery_soc, now_ms) &&
	        data_point_valid(&d->mppt1_power, now_ms) &&
	        data_point_valid(&d->mppt2_power, now_ms) &&
	        data_point_valid(&d->mppt3_power, now_ms) &&
	        data_point_valid(&d->aux_power, now_ms) &&
	        data_point_valid(&d->gradient, now_ms) &&
	        data_point_valid(&d->wind_speed, now_ms)) ? TRUE : FALSE;
}
