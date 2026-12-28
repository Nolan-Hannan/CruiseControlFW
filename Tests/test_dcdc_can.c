/* Host test. From the repo root:
 *   cc -std=c11 -Wall -Wextra -Werror -pedantic -ICore/Inc -ICore/Inc/SysLib \
 *      Tests/test_dcdc_can.c Core/Src/{dcdc_can,bms_can,can_dispatch,vehicle_data}.c \
 *      -lm -o /tmp/test_dcdc_can && /tmp/test_dcdc_can
 */
#include "bms_can.h"
#include "can_dispatch.h"
#include "dcdc_can.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static const sys_canFrame_t *pending;
static sys_canBus_t pending_bus;

uint8_t sys_canRead(sys_canBus_t bus, sys_canFrame_t *frame) {
	if (pending == NULL || bus != pending_bus) {
		return FALSE;
	}
	*frame = *pending;
	pending = NULL;
	return TRUE;
}

static void dispatch(sys_canBus_t bus, const sys_canFrame_t *frame, vehicle_data_t *data) {
	pending_bus = bus;
	pending = frame;
	assert(can_dispatch_process(data) == 1U && pending == NULL);
}

static void assertNear(float actual, float expected) {
	assert(fabsf(actual - expected) < 0.001f);
}

/* Signed wire samples and synthetic verified settings, for tests only. */
static const sys_canFrame_t frame0 = {
	DCDC_CAN_ID, FALSE, 8U, {0, 0x09, 0xC4, 0xFC, 0x18, 0, 0, 0}, 100U
};
static const sys_canFrame_t frame1 = {
	DCDC_CAN_ID, FALSE, 8U, {1, 0x80, 0, 0x7F, 0xFF, 0xFF, 0xF5, 0xA5}, 125U
};
static const sys_canFrame_t pack = {
	BMS_CAN_PACK_ID, FALSE, 8U, {0x03, 0xDE, 0, 0, 0, 0xBF, 0, 0}, 110U /* 100 V */
};
static const dcdc_can_config_t verified = {
	.frame1_layout_verified = TRUE, .battery_side_power_verified = TRUE, .input_draw_sign = 1
};

static void testDecode(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	dcdc_can_init(NULL);
	dispatch(SYS_CAN_LV, &frame0, &data);
	assert(data_point_valid(&data.dcdc.input_current, 100U));
	assertNear(data.dcdc.input_current.value, 2.5f);
	assertNear(data.dcdc.can_current.value, -1.0f);
	assert(data.dcdc.load1_current.value == 0.0f && data.dcdc.load1_current.source_healthy);
	assert(data.dcdc.alarm_flags_valid && data.dcdc.alarm_flags == 0 && data.dcdc.alarm_rx_time_ms == 100U);
	dispatch(SYS_CAN_LV, &pack, &data);
	dispatch(SYS_CAN_LV, &frame1, &data);
	dcdc_can_update_aux_power(&data, 125U);
	assert(!data.aux_power.source_healthy && !data.dcdc.load2_current.source_healthy);

	dcdc_can_init(&verified);
	dispatch(SYS_CAN_LV, &frame1, &data);
	assertNear(data.dcdc.load2_current.value, -32.768f);
	assertNear(data.dcdc.load3_current.value, 32.767f);
	assertNear(data.dcdc.load4_current.value, -0.011f);
	assert(data.dcdc.load2_current.last_updated_ms == 125U);
	assert(data.dcdc.load3_current.last_updated_ms == 125U);
	assert(data.dcdc.load4_current.last_updated_ms == 125U);
	assert(data.dcdc.input_current.last_updated_ms == 100U);
	assert(!data_point_valid(&data.dcdc.input_current, 1125U));
	assert(data_point_valid(&data.dcdc.load4_current, 1125U));
	dcdc_can_update_aux_power(&data, 125U);
	assertNear(data.aux_power.value, 250.0f);
	assert(data_point_valid(&data.aux_power, 125U) && data.aux_power.last_updated_ms == 100U);
}

static void testBadFrames(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	dcdc_can_init(&verified);
	dispatch(SYS_CAN_HV, &frame0, &data);
	sys_canFrame_t bad = frame0;
	bad.ext = TRUE;
	dispatch(SYS_CAN_LV, &bad, &data);
	bad = frame0;
	bad.id = 0x303U;
	dispatch(SYS_CAN_LV, &bad, &data);
	assert(!data.dcdc.input_current.source_healthy && !data.dcdc.alarm_flags_valid);

	dispatch(SYS_CAN_LV, &frame0, &data);
	dispatch(SYS_CAN_LV, &pack, &data);
	dispatch(SYS_CAN_LV, &frame1, &data);
	dcdc_can_update_aux_power(&data, 125U);
	bad = frame0;
	bad.data[0] = 2U;
	bad.rxTimeMs = 130U;
	dispatch(SYS_CAN_LV, &bad, &data);
	assert(data.dcdc.input_current.last_updated_ms == 100U && data.dcdc.load2_current.last_updated_ms == 125U);
	assert(data.dcdc.input_current.source_healthy && data.dcdc.load2_current.source_healthy);

	bad = frame1;
	bad.dlc = 7U;
	bad.rxTimeMs = 131U;
	dispatch(SYS_CAN_LV, &bad, &data);
	assert(!data.dcdc.load2_current.source_healthy && data.dcdc.load2_current.last_updated_ms == 125U);
	assert(data_point_valid(&data.aux_power, 131U));

	bad = frame0;
	bad.data[7] = 0x80U;
	bad.rxTimeMs = 132U;
	dispatch(SYS_CAN_LV, &bad, &data);
	assert(data.dcdc.alarm_flags_valid && data.dcdc.alarm_flags == 0x80U && data.dcdc.alarm_rx_time_ms == 132U);
	assert(!data.dcdc.input_current.source_healthy && !data.dcdc.can_current.source_healthy);
	assert(!data.dcdc.load1_current.source_healthy && !data.aux_power.source_healthy);
	assert(data.dcdc.input_current.last_updated_ms == 100U && data.aux_power.last_updated_ms == 100U);

	sys_canFrame_t clean = frame0;
	clean.rxTimeMs = 133U;
	dispatch(SYS_CAN_LV, &clean, &data);
	dcdc_can_update_aux_power(&data, 133U);
	assert(data_point_valid(&data.aux_power, 133U) && data.dcdc.alarm_flags == 0);
	bad = clean;
	bad.dlc = 7U;
	bad.rxTimeMs = 134U;
	dispatch(SYS_CAN_LV, &bad, &data);
	assert(!data.dcdc.alarm_flags_valid && data.dcdc.alarm_rx_time_ms == 133U);
	assert(!data.dcdc.input_current.source_healthy && data.dcdc.input_current.last_updated_ms == 133U);
	assert(!data.aux_power.source_healthy && data.aux_power.last_updated_ms == 110U);
}

static void testPowerFreshness(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	dcdc_can_init(&verified);
	sys_canFrame_t current = frame0;
	current.rxTimeMs = 10U;
	dispatch(SYS_CAN_LV, &current, &data);
	dcdc_can_update_aux_power(&data, 10U);
	assert(!data.aux_power.source_healthy); /* Missing voltage. */
	sys_canFrame_t voltage = pack;
	voltage.rxTimeMs = UINT32_MAX - 499U;
	dispatch(SYS_CAN_LV, &voltage, &data);
	dcdc_can_update_aux_power(&data, 500U);
	assert(data_point_valid(&data.aux_power, 500U));
	assert(data.aux_power.last_updated_ms == voltage.rxTimeMs);
	dcdc_can_update_aux_power(&data, 501U);
	assert(!data_point_valid(&data.aux_power, 501U) && data.aux_power.source_healthy);
	assert(data.aux_power.last_updated_ms == voltage.rxTimeMs); /* Stale voltage. */

	voltage.rxTimeMs = 501U;
	dispatch(SYS_CAN_LV, &voltage, &data);
	dcdc_can_update_aux_power(&data, 1010U);
	assert(data_point_valid(&data.aux_power, 1010U));
	assert(data.aux_power.last_updated_ms == current.rxTimeMs);
	dcdc_can_update_aux_power(&data, 1011U);
	assert(!data_point_valid(&data.aux_power, 1011U) && data.aux_power.last_updated_ms == current.rxTimeMs);

	current.rxTimeMs = 1012U;
	current.data[1] = 0xF6;
	current.data[2] = 0x3C; /* -2.5 A */
	dispatch(SYS_CAN_LV, &current, &data);
	dcdc_can_update_aux_power(&data, 1012U);
	assert(!data.aux_power.source_healthy && data.dcdc.input_current.value < 0.0f);
	dcdc_can_config_t inverted = verified;
	inverted.input_draw_sign = -1;
	dcdc_can_init(&inverted);
	dcdc_can_update_aux_power(&data, 1012U);
	assert(data_point_valid(&data.aux_power, 1012U));
	assertNear(data.aux_power.value, 250.0f);
	assert(data.aux_power.last_updated_ms == voltage.rxTimeMs);

	voltage.dlc = 7U;
	voltage.rxTimeMs = 1013U;
	dispatch(SYS_CAN_LV, &voltage, &data);
	dcdc_can_update_aux_power(&data, 1013U);
	assert(!data.aux_power.source_healthy && data.aux_power.last_updated_ms == 501U);
}

int main(void) {
	static const canRoute_t routes[] = {
		{DCDC_CAN_BUS, DCDC_CAN_ID, DCDC_CAN_EXT, dcdc_can_handle, 0U},
		{SYS_CAN_LV, BMS_CAN_PACK_ID, FALSE, bms_can_handle, 0U}
	};
	can_dispatch_init(routes, sizeof(routes) / sizeof(routes[0]));
	testDecode();
	testBadFrames();
	testPowerFreshness();
	puts("dcdc_can: all checks passed");
	return 0;
}
