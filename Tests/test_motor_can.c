/* Host test. From the repo root:
 *   cc -std=c11 -Wall -Wextra -Werror -pedantic -ICore/Inc -ICore/Inc/SysLib \
 *      -ICore/Inc/CruiseControl Tests/test_motor_can.c Core/Src/motor_can.c \
 *      Core/Src/can_dispatch.c Core/Src/vehicle_data.c Core/Src/CruiseControl/cc_state.c \
 *      -lm -o /tmp/test_motor_can && /tmp/test_motor_can
 */
#include "can_dispatch.h"
#include "cc_state.h"
#include "motor_can.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static const sys_canFrame_t measurements = {
	MOTOR_CAN_MEASUREMENTS_ID, TRUE, 8U, {0xB0, 0x04, 0x6C, 0x03, 0xD2, 0x04, 0, 0}, 50U
};
static const sys_canFrame_t status = {
	MOTOR_CAN_STATUS_ID, TRUE, 8U, {102, 25, 80, 0, 0xF9, 0xA9, 0, 0}, 75U
};

static void assertNear(float actual, float expected) {
	assert(fabsf(actual - expected) < 0.001f);
}

static void testMeasurements(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	motor_can_init(0.0f, 0.0f);
	motor_can_handle(&measurements, &data, 0U);
	assert(data.motor.motor_rpm.value == 1200.0f);
	assertNear(data.motor.motor_current.value, 87.6f);
	assertNear(data.motor.battery_voltage.value, 123.4f);
	assert(!validate_cc_data(&data, 50U));
	assert(data.motor.motor_rpm.last_updated_ms == 50U);
	assert(data_point_valid(&data.motor.motor_rpm, 150U));
	assert(!data_point_valid(&data.motor.motor_rpm, 151U));
	assert(data_point_valid(&data.motor.motor_current, 1050U));
	assert(!data_point_valid(&data.motor.motor_current, 1051U));

	/* Synthetic geometry for the conversion test only. */
	motor_can_init(2.0f, 4.0f);
	sys_canFrame_t frame = measurements;
	frame.rxTimeMs = UINT32_MAX - 20U;
	motor_can_handle(&frame, &data, 0U);
	assertNear(data.current_speed.value, 10.0f);
	assert(data.current_speed.last_updated_ms == frame.rxTimeMs);
	assert(validate_cc_data(&data, 79U));
	assert(!validate_cc_data(&data, 80U));
}

static void testInvalidMeasurements(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	motor_can_init(2.0f, 4.0f);
	sys_canFrame_t maximum = {
		MOTOR_CAN_MEASUREMENTS_ID, TRUE, 8U, {0x70, 0x17, 0xA0, 0x0F, 0x08, 0x07, 0, 0}, 50U
	};
	motor_can_handle(&maximum, &data, 0U);
	assert(validate_cc_data(&data, 50U));
	assert(data.motor.motor_rpm.value == 6000.0f);
	assertNear(data.motor.motor_current.value, 400.0f);
	assertNear(data.motor.battery_voltage.value, 180.0f);

	for (unsigned offset = 0U; offset <= 4U; offset += 2U) {
		sys_canFrame_t frame = maximum;
		frame.data[offset]++; /* One count beyond the limit for this signal. */
		frame.rxTimeMs = 60U;
		motor_can_handle(&frame, &data, 0U);
		assert(!validate_cc_data(&data, 60U));
		assert(data.motor.motor_rpm.last_updated_ms == 50U);
		assert(data.motor.motor_current.last_updated_ms == 50U);
		assert(data.motor.battery_voltage.last_updated_ms == 50U);
		assert(data.motor.fault_flags_valid && data.motor.fault_rx_time_ms == 60U);
	}
	maximum.dlc = 7U;
	maximum.rxTimeMs = 70U;
	motor_can_handle(&maximum, &data, 0U);
	assert(!data.motor.fault_flags_valid && data.motor.fault_rx_time_ms == 60U);
	assert(data.current_speed.last_updated_ms == 50U);
}

static void testStatus(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	motor_can_handle(&status, &data, 0U);
	assertNear(data.motor.throttle_voltage.value, 2.0f);
	assert(data.motor.controller_temperature.value == -15.0f);
	assert(data.motor.motor_temperature.value == 50.0f);
	assert(data.motor.commanded_direction == 1U && data.motor.actual_direction == 2U);
	assert(data.motor.switch_flags == 0xA9U);
	assert(data.motor.status_valid && data.motor.status_rx_time_ms == 75U);
	assert(data_point_valid(&data.motor.throttle_voltage, 1075U));
	assert(!data_point_valid(&data.motor.throttle_voltage, 1076U));

	sys_canFrame_t frame = status;
	frame.rxTimeMs = 125U;
	frame.data[4] = 3U;
	motor_can_handle(&frame, &data, 0U);
	assert(!data.motor.status_valid && data.motor.status_rx_time_ms == 75U);
	assert(data.motor.commanded_direction == 3U);
	frame.rxTimeMs = 175U;
	frame.dlc = 5U;
	motor_can_handle(&frame, &data, 0U);
	assert(!data.motor.throttle_voltage.source_healthy);
	assert(data.motor.throttle_voltage.last_updated_ms == 125U);
}

static void testFaultBits(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	motor_can_init(2.0f, 4.0f);
	for (unsigned bit = 0U; bit < 16U; bit++) {
		const uint16_t raw_fault = (uint16_t)(1U << bit);
		const int reserved = (raw_fault & 0x3108U) != 0U;
		sys_canFrame_t frame = measurements;
		frame.data[6] = (uint8_t)raw_fault;
		frame.data[7] = (uint8_t)(raw_fault >> 8U);
		motor_can_handle(&frame, &data, 0U);
		motor_can_apply_speed_fault(&data);
		assert(data.motor.fault_flags_valid && data.motor.fault_flags == raw_fault);
		assert(validate_cc_data(&data, frame.rxTimeMs) == reserved);
	}
}

static sys_canFrame_t queued[SYS_CAN_BUS_COUNT][3];
static unsigned queue_size[SYS_CAN_BUS_COUNT];
static unsigned queue_tail[SYS_CAN_BUS_COUNT];

uint8_t sys_canRead(sys_canBus_t bus, sys_canFrame_t *frame) {
	if (queue_tail[bus] == queue_size[bus]) {
		return FALSE;
	}
	*frame = queued[bus][queue_tail[bus]++];
	return TRUE;
}

static void testDispatchAndCruise(void) {
	static const canRoute_t routes[] = {
		{SYS_CAN_HV, MOTOR_CAN_MEASUREMENTS_ID, TRUE, motor_can_handle, 0U},
		{SYS_CAN_HV, MOTOR_CAN_STATUS_ID, TRUE, motor_can_handle, 0U}
	};
	vehicle_data_t data;
	vehicle_data_init(&data);
	motor_can_init(2.0f, 4.0f);
	can_dispatch_init(routes, 2U);
	cc_state_init();

	queued[SYS_CAN_LV][0] = measurements; /* Same ID, wrong bus. */
	queue_size[SYS_CAN_LV] = 1U;
	queued[SYS_CAN_HV][0] = measurements;
	queued[SYS_CAN_HV][0].ext = FALSE;
	queued[SYS_CAN_HV][1] = measurements;
	queued[SYS_CAN_HV][1].id ^= 0x10000000U; /* Same lower bits, wrong extended ID. */
	queue_size[SYS_CAN_HV] = 2U;
	assert(can_dispatch_process(&data) == 3U);
	assert(!data.motor.fault_flags_valid);
	assert(!validate_cc_data(&data, 50U));

	queued[SYS_CAN_HV][2] = measurements;
	queue_size[SYS_CAN_HV] = 3U;
	assert(can_dispatch_process(&data) == 1U);
	cc_state_update(TRUE, validate_cc_data(&data, 50U), TRUE);
	assert(cc_state_get() == CC_STATE_MANUAL);

	queued[SYS_CAN_HV][0] = measurements;
	queued[SYS_CAN_HV][0].data[6] = 0x10U; /* Stall. */
	queued[SYS_CAN_HV][0].rxTimeMs = 100U;
	queued[SYS_CAN_HV][1] = measurements;
	queued[SYS_CAN_HV][1].rxTimeMs = 150U;
	queued[SYS_CAN_HV][2] = status;
	queued[SYS_CAN_HV][2].rxTimeMs = 150U;
	queue_tail[SYS_CAN_HV] = 0U;
	assert(can_dispatch_process(&data) == 3U);
	assert(data.motor.status_valid && data.motor.status_rx_time_ms == 150U);
	assert(data.motor.motor_rpm.last_updated_ms == 150U);
	motor_can_apply_speed_fault(&data);
	cc_state_update(TRUE, validate_cc_data(&data, 150U), TRUE);
	assert(cc_state_get() == CC_STATE_OFF); /* Fault wins over a simultaneous press. */

	queued[SYS_CAN_HV][0] = measurements;
	queued[SYS_CAN_HV][0].rxTimeMs = 200U;
	queue_size[SYS_CAN_HV] = 1U;
	queue_tail[SYS_CAN_HV] = 0U;
	assert(can_dispatch_process(&data) == 1U);
	motor_can_apply_speed_fault(&data);
	assert(validate_cc_data(&data, 200U));
	cc_state_update(FALSE, validate_cc_data(&data, 200U), TRUE);
	assert(cc_state_get() == CC_STATE_OFF); /* Recovery requires a new mode press. */
}

int main(void) {
	testMeasurements();
	testInvalidMeasurements();
	testStatus();
	testFaultBits();
	testDispatchAndCruise();
	puts("motor_can: all checks passed");
	return 0;
}
