/* From the repo root:
 *   cc -std=c11 -Wall -Wextra -Werror -pedantic -ITests/can_hal_stub \
 *      -ICore/Inc -ICore/Inc/SysLib -ICore/Inc/CruiseControl Tests/test_bms_can.c \
 *      Core/Src/{bms_can,motor_can,mppt_can,can_dispatch,vehicle_data}.c \
 *      Core/Src/SysLib/sys_can.c Core/Src/CruiseControl/cc_state.c \
 *      -lm -o /tmp/test_bms_can && /tmp/test_bms_can
 * Replay the reference capture by piping unzip -p output to the test with --replay.
 */
#include "can_dispatch.h"
#include "cc_state.h"
#include "motor_can.h"
#include "mppt_can.h"
#include "bms_can.h"
#include "sys_time.h"
#include "main.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

CAN_HandleTypeDef hcan1 = {SYS_CAN_LV};
CAN_HandleTypeDef hcan2 = {SYS_CAN_HV};
static CAN_FilterTypeDef banks[SYS_CAN_LV_FILTER_CAPACITY + SYS_CAN_HV_FILTER_CAPACITY];
static const sys_canFrame_t *pending;
static uint32_t rx_ms;

uint32_t sys_getTimeMs(void) { return rx_ms; }

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, const CAN_FilterTypeDef *filter) {
	assert(filter->SlaveStartFilterBank == SYS_CAN_LV_FILTER_CAPACITY);
	assert(filter->FilterBank < sizeof(banks) / sizeof(banks[0]));
	assert((filter->FilterBank < SYS_CAN_LV_FILTER_CAPACITY) == (hcan->bus == SYS_CAN_LV));
	assert(filter->FilterMode == CAN_FILTERMODE_IDMASK && filter->FilterScale == CAN_FILTERSCALE_32BIT);
	assert(filter->FilterFIFOAssignment == CAN_FILTER_FIFO0);
	banks[filter->FilterBank] = *filter;
	return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan) { (void)hcan; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *hcan, uint32_t interrupts) {
	(void)hcan;
	assert(interrupts & CAN_IT_RX_FIFO0_MSG_PENDING);
	return HAL_OK;
}

uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *hcan, uint32_t fifo) {
	(void)hcan;
	assert(fifo == CAN_RX_FIFO0);
	return pending != NULL;
}

HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan, uint32_t fifo,
                                      CAN_RxHeaderTypeDef *header, uint8_t *bytes) {
	(void)hcan;
	assert(pending != NULL && fifo == CAN_RX_FIFO0);
	*header = (CAN_RxHeaderTypeDef){pending->id, pending->id, pending->ext ? CAN_ID_EXT : 0U,
	                               CAN_RTR_DATA, pending->dlc};
	memcpy(bytes, pending->data, 8U);
	pending = NULL;
	return HAL_OK;
}

/* Model the bxCAN compare before invoking the production receive callback. */
static uint8_t receive(sys_canBus_t bus, const sys_canFrame_t *frame, uint8_t remote) {
	const uint32_t id = frame->ext ? (frame->id << 3U) | 4U : frame->id << 21U;
	const uint32_t incoming = id | (remote ? 2U : 0U);
	const size_t first = bus == SYS_CAN_LV ? 0U : SYS_CAN_LV_FILTER_CAPACITY;
	const size_t count = bus == SYS_CAN_LV ? SYS_CAN_LV_FILTER_CAPACITY : SYS_CAN_HV_FILTER_CAPACITY;
	for (size_t i = first; i < first + count; i++) {
		const CAN_FilterTypeDef *filter = &banks[i];
		const uint32_t key = (filter->FilterIdHigh << 16U) | filter->FilterIdLow;
		const uint32_t mask = (filter->FilterMaskIdHigh << 16U) | filter->FilterMaskIdLow;
		if (filter->FilterActivation && (incoming & mask) == (key & mask)) {
			rx_ms = frame->rxTimeMs;
			pending = frame;
			HAL_CAN_RxFifo0MsgPendingCallback(bus == SYS_CAN_LV ? &hcan1 : &hcan2);
			assert(pending == NULL);
			return TRUE;
		}
	}
	return FALSE;
}

static void setupRoutes(void) {
	static const canRoute_t routes[] = {
		{SYS_CAN_LV, BMS_CAN_PACK_ID, FALSE, bms_can_handle, 0U},
		{SYS_CAN_LV, BMS_CAN_CURRENT_ID, FALSE, bms_can_handle, 0U},
		{SYS_CAN_LV, BMS_CAN_STATUS_ID, FALSE, bms_can_handle, 0U},
		{SYS_CAN_LV, MPPT_CAN_DEFAULT_BASE(0), FALSE, mppt_can_handle, 0U},
		{SYS_CAN_HV, MOTOR_CAN_MEASUREMENTS_ID, TRUE, motor_can_handle, 0U}
	};
	const size_t route_count = sizeof(routes) / sizeof(routes[0]);
	sys_canFilter_t filters[SYS_CAN_LV_FILTER_CAPACITY + 1U]; /* All LV banks and one HV bank. */
	for (size_t i = 0U; i < route_count; i++) {
		filters[i] = (sys_canFilter_t){routes[i].bus, routes[i].id, routes[i].ext};
	}
	/* Fill the remaining LV banks to exercise the split at full LV capacity. */
	for (size_t i = route_count; i < sizeof(filters) / sizeof(filters[0]); i++) {
		filters[i] = (sys_canFilter_t){SYS_CAN_LV, 0x7FFU - (uint32_t)i, FALSE};
	}
	assert(sys_canInit(filters, sizeof(filters) / sizeof(filters[0])));
	assert(banks[SYS_CAN_LV_FILTER_CAPACITY - 1U].FilterActivation == ENABLE);
	assert(banks[SYS_CAN_LV_FILTER_CAPACITY].FilterActivation == ENABLE);
	can_dispatch_init(routes, route_count);
}

static const sys_canFrame_t example = {
	BMS_CAN_PACK_ID, FALSE, 8U, {0x04, 0x34, 0x04, 0x33, 0x00, 0xBF, 0x00, 0x6E}, 100U
};

static void testSoc(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	assert(!data_point_valid(&data.battery_soc, 0U));
	const uint16_t soc_values[] = {0x0000U, 0x0001U, 0x0014U, 0x0064U, 0x00BFU, 0x00C8U, 0x00C9U, 0xFFFFU};
	const float expected[] = {0.0f, 0.5f, 10.0f, 50.0f, 95.5f, 100.0f};
	sys_canFrame_t frame = example;
	for (size_t i = 0U; i < sizeof(soc_values) / sizeof(soc_values[0]); i++) {
		frame.data[4] = (uint8_t)(soc_values[i] >> 8U);
		frame.data[5] = (uint8_t)soc_values[i];
		frame.rxTimeMs = 100U + (uint32_t)i;
		assert(receive(SYS_CAN_LV, &frame, FALSE));
		assert(can_dispatch_process(&data) == 1U);
		if (i < sizeof(expected) / sizeof(expected[0])) {
			assert(data_point_valid(&data.battery_soc, frame.rxTimeMs));
			assert(data.battery_soc.value == expected[i] && data.battery_soc.last_updated_ms == frame.rxTimeMs);
			assert(vehicle_data_soc_allows_power_opt(&data, frame.rxTimeMs) == (expected[i] > 10.0f));
		} else {
			assert(!data.battery_soc.source_healthy && data.battery_soc.last_updated_ms == 105U);
			assert(data.battery_soc.value == 100.0f);
		}
	}
	frame = example;
	frame.rxTimeMs = UINT32_MAX - 500U;
	assert(receive(SYS_CAN_LV, &frame, FALSE));
	assert(can_dispatch_process(&data) == 1U);
	assert(data.battery_soc.value == 95.5f && data.battery_soc.last_updated_ms == frame.rxTimeMs);
	assert(data_point_valid(&data.battery_soc, 498U)); /* 999 ms */
	assert(data_point_valid(&data.battery_soc, 499U)); /* 1000 ms */
	assert(!data_point_valid(&data.battery_soc, 500U) && data.battery_soc.source_healthy);
	assert(!vehicle_data_soc_allows_power_opt(&data, 500U));
	assert(fabsf(data.bms.pack_inst_voltage.value - 108.6f) < 0.001f);
	assert(fabsf(data.bms.pack_open_voltage.value - 107.5f) < 0.001f);
	assert(fabsf(data.bms.input_supply_voltage.value - 11.0f) < 0.001f);

	frame.dlc = 7U;
	frame.rxTimeMs = 550U;
	assert(receive(SYS_CAN_LV, &frame, FALSE));
	assert(can_dispatch_process(&data) == 1U);
	assert(!data.battery_soc.source_healthy && data.battery_soc.last_updated_ms == UINT32_MAX - 500U);
	assert(!data.bms.pack_inst_voltage.source_healthy);
}

static void testSupplementary(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	const sys_canFrame_t current = {BMS_CAN_CURRENT_ID, FALSE, 8U, {0, 20, 0, 200, 1, 44, 0, 50}, 100U};
	const sys_canFrame_t status = {BMS_CAN_STATUS_ID, FALSE, 8U, {0, 1, 2, 3, 4, 5, 6, 7}, 101U};
	assert(receive(SYS_CAN_LV, &current, FALSE) && receive(SYS_CAN_LV, &status, FALSE));
	assert(can_dispatch_process(&data) == 2U);
	assert(data.bms.charge_current_limit.value == 20.0f && data.bms.discharge_current_limit.value == 200.0f);
	assert(data.bms.pack_current.value == 30.0f && fabsf(data.bms.pack_resistance.value - 0.05f) < 0.0001f);
	assert(data_point_valid(&data.bms.pack_current, 1100U));
	assert(!data_point_valid(&data.bms.pack_current, 1101U));
	assert(data.bms.status_valid && data.bms.status_rx_time_ms == 101U);
	assert(data.bms.relay_state == 1 && data.bms.current_limits_status == 0x0203);
	assert(data.bms.failsafe_statuses == 4 && data.bms.dtc_flags_1 == 5 && data.bms.dtc_flags_2 == 0x0607);
	assert(!data_point_valid(&data.battery_soc, 101U));
}

static void testTraffic(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	sys_canFrame_t wrong_frame = example;
	wrong_frame.id = 0x380U;
	assert(!receive(SYS_CAN_LV, &wrong_frame, FALSE));
	assert(!receive(SYS_CAN_HV, &example, FALSE));
	assert(!receive(SYS_CAN_LV, &example, TRUE));
	wrong_frame = example;
	wrong_frame.ext = TRUE;
	assert(!receive(SYS_CAN_LV, &wrong_frame, FALSE));

	const sys_canFrame_t mppt = {MPPT_CAN_DEFAULT_BASE(0), FALSE, 8U, {0, 0, 0x80, 0x42, 0, 0, 0x20, 0x40}, 50U};
	const sys_canFrame_t motor_frame = {MOTOR_CAN_MEASUREMENTS_ID, TRUE, 8U, {0xB0, 4}, 50U};
	wrong_frame = motor_frame;
	wrong_frame.id ^= 0x10000000U;
	assert(!receive(SYS_CAN_HV, &wrong_frame, FALSE));
	sys_canFrame_t cell = {0x036U, FALSE, 8U, {0}, 0U};
	/* Model 32 s of unrelated 4 ms frames, with a long pause in draining. */
	for (unsigned i = 0U; i < 8000U; i++) {
		cell.rxTimeMs = i * 4U;
		assert(!receive(SYS_CAN_LV, &cell, FALSE));
		if (i == 12U) {
			assert(receive(SYS_CAN_LV, &example, FALSE));
			assert(receive(SYS_CAN_LV, &mppt, FALSE));
			assert(receive(SYS_CAN_HV, &motor_frame, FALSE));
		}
	}
	assert(sys_canPending(SYS_CAN_LV) == 2U && sys_canPending(SYS_CAN_HV) == 1U);
	assert(sys_canDropped(SYS_CAN_LV) == 0U && sys_canDropped(SYS_CAN_HV) == 0U);
	assert(can_dispatch_process(&data) == 3U);
	assert(data.battery_soc.value == 95.5f && data.battery_soc.last_updated_ms == 100U);
	assert(data.mppt[0].input_voltage.value == 64.0f && data.motor.motor_rpm.value == 1200.0f);
}

static void testControlPermission(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	cc_state_init();
	cc_state_update(TRUE, TRUE, vehicle_data_soc_allows_power_opt(&data, 0U));
	assert(cc_state_get() == CC_STATE_MANUAL);
	cc_state_update(TRUE, TRUE, vehicle_data_soc_allows_power_opt(&data, 1U));
	assert(cc_state_get() == CC_STATE_OFF);
	assert(receive(SYS_CAN_LV, &example, FALSE));
	assert(can_dispatch_process(&data) == 1U);
	cc_state_update(TRUE, TRUE, vehicle_data_soc_allows_power_opt(&data, 100U));
	cc_state_update(TRUE, TRUE, vehicle_data_soc_allows_power_opt(&data, 101U));
	assert(cc_state_get() == CC_STATE_POWER_OPT);
	cc_state_update(TRUE, TRUE, vehicle_data_soc_allows_power_opt(&data, 1101U));
	assert(cc_state_get() == CC_STATE_OFF);
	cc_state_update(TRUE, TRUE, vehicle_data_soc_allows_power_opt(&data, 1102U));
	assert(cc_state_get() == CC_STATE_MANUAL);
	cc_state_update(FALSE, TRUE, vehicle_data_soc_allows_power_opt(&data, 1103U));
	assert(cc_state_get() == CC_STATE_MANUAL);
}

static void replayCapture(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	unsigned soc_count = 0U;
	unsigned cell_count = 0U;
	char line[128];
	while (fgets(line, sizeof(line), stdin) != NULL) {
		/* SLCAN standard data frame: t + ID (3) + DLC (1) + bytes + timestamp (4). */
		if (line[0] != 't' || strcspn(line, "\r\n") != 25U || line[4] != '8') {
			continue;
		}
		unsigned id, time_ms;
		assert(sscanf(line + 1, "%3x", &id) == 1 && sscanf(line + 21, "%4x", &time_ms) == 1);
		sys_canFrame_t frame = {id, FALSE, 8U, {0}, time_ms};
		for (size_t i = 0U; i < sizeof(frame.data); i++) {
			unsigned byte;
			assert(sscanf(line + 5U + 2U * i, "%2x", &byte) == 1);
			frame.data[i] = (uint8_t)byte;
		}
		const uint8_t accepted = receive(SYS_CAN_LV, &frame, FALSE);
		if (frame.id == 0x036U) {
			assert(!accepted);
			cell_count++;
		} else if (accepted) {
			assert(can_dispatch_process(&data) == 1U);
			if (frame.id == BMS_CAN_PACK_ID) {
				assert(data_point_valid(&data.battery_soc, frame.rxTimeMs));
				assert(data.battery_soc.last_updated_ms == frame.rxTimeMs && data.battery_soc.value == 95.5f);
				soc_count++;
			}
		}
	}
	assert(!ferror(stdin) && soc_count == 677U && cell_count == 8103U);
	printf("bms_can: capture replay decoded %u SOC frames at 95.5%% and filtered %u cell broadcasts\n",
	       soc_count, cell_count);
}

int main(int argc, char **argv) {
	setupRoutes();
	testSoc();
	testSupplementary();
	testTraffic();
	testControlPermission();
	puts("bms_can: all host checks passed");
	if (argc == 2 && strcmp(argv[1], "--replay") == 0) {
		replayCapture();
	}
	return 0;
}
