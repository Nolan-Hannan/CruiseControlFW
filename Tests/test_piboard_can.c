/* Host check with the real wall clock and dispatcher. From the repo root:
 *   cc -std=c11 -Wall -Wextra -Werror -pedantic -ITests/can_hal_stub \
 *      -ICore/Inc -ICore/Inc/SysLib Tests/test_piboard_can.c \
 *      Core/Src/{piboard_can,can_dispatch,vehicle_data}.c Core/Src/SysLib/sys_time.c \
 *      -lm -o /tmp/test_piboard_can && /tmp/test_piboard_can
 */
#include "can_dispatch.h"
#include "piboard_can.h"
#include "sys_time.h"
#include "main.h"

#include <assert.h>
#include <float.h>
#include <stdio.h>

TIM_HandleTypeDef htim2;
wall_clock_t wall_clock;

uint32_t HAL_GetTick(void) { return 0U; }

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

static void dispatchOn(sys_canBus_t bus, const sys_canFrame_t *frame, vehicle_data_t *data) {
	pending_bus = bus;
	pending = frame;
	assert(can_dispatch_process(data) == 1U && pending == NULL);
}

/* These are synthetic protocol settings for the host tests. */
static const piboard_can_config_t verified_profile = {
	.gps = {TRUE, PIBOARD_CAN_ORDER_LITTLE_ENDIAN, 0x42, 2500U},
	.wind = {TRUE, PIBOARD_CAN_ORDER_LITTLE_ENDIAN, 5U, 4U, 0xA0, 1.0f, 0.0f}
};

static const sys_canFrame_t gps = {
	PIBOARD_CAN_GPS_ID, FALSE, 8U, {0xE8, 0x07, 2, 29, 23, 59, 58, 0x42}, 100U
};
static const sys_canFrame_t wind = {
	PIBOARD_CAN_WIND_ID, FALSE, 5U, {0, 0, 0x20, 0xC0, 0xA0}, 100U /* -2.5 m/s */
};

static void testUnverified(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	sys_wallClockInit(&wall_clock);
	piboard_can_config_t config = verified_profile;
	config.gps.verified = FALSE;
	config.wind.verified = FALSE;
	piboard_can_init(&config);
	dispatchOn(SYS_CAN_LV, &gps, &data);
	dispatchOn(SYS_CAN_LV, &wind, &data);
	assert(!sys_wallClockValid(&wall_clock, 100U) && wall_clock.last_updated_ms == 0U);
	assert(!data_point_valid(&data.wind_speed, 100U) && data.wind_speed.last_updated_ms == 0U);

	config = verified_profile;
	config.gps.max_sync_age_ms = 0U;
	config.wind.fault_byte = 5U; /* Outside the payload. */
	piboard_can_init(&config);
	dispatchOn(SYS_CAN_LV, &gps, &data);
	dispatchOn(SYS_CAN_LV, &wind, &data);
	assert(!sys_wallClockValid(&wall_clock, 100U) && !data_point_valid(&data.wind_speed, 100U));
}

static void testRouting(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	sys_wallClockInit(&wall_clock);
	piboard_can_init(&verified_profile);
	dispatchOn(SYS_CAN_HV, &gps, &data);
	dispatchOn(SYS_CAN_HV, &wind, &data);
	sys_canFrame_t wrong_frame = gps;
	wrong_frame.ext = TRUE;
	dispatchOn(SYS_CAN_LV, &wrong_frame, &data);
	wrong_frame = wind;
	wrong_frame.id = 0x303U;
	dispatchOn(SYS_CAN_LV, &wrong_frame, &data);
	assert(!sys_wallClockValid(&wall_clock, 100U));
	assert(!data_point_valid(&data.wind_speed, 100U));
}

static void testGps(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	sys_wallClockInit(&wall_clock);
	piboard_can_init(&verified_profile);
	dispatchOn(SYS_CAN_LV, &gps, &data);
	assert(wall_clock.last_updated_ms == gps.rxTimeMs);
	assert(wall_clock.anchor.year == 2024U && wall_clock.anchor.month == 2U && wall_clock.anchor.day == 29U);
	world_time_t time;
	assert(sys_wallClockGet(&wall_clock, 2100U, &time));
	assert(time.month == 3U && time.day == 1U && time.hours == 0U && time.min == 0U && time.sec == 0U);
	assert(sys_wallClockValid(&wall_clock, 2600U));
	assert(!sys_wallClockValid(&wall_clock, 2601U));
	const uint32_t anchor_sec = wall_clock.anchor.total_sec;

	const struct { uint8_t index, bad_value; } invalid[] = {
		{0U, 0xE7}, /* 2023 is not a leap year. */
		{2U, 13U}, {3U, 30U}, {4U, 24U}, {5U, 60U}, {6U, 60U}, {7U, 0U}
	};
	for (size_t i = 0U; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
		dispatchOn(SYS_CAN_LV, &gps, &data);
		assert(sys_wallClockValid(&wall_clock, 100U));
		sys_canFrame_t bad = gps;
		bad.data[invalid[i].index] = invalid[i].bad_value;
		bad.rxTimeMs = 101U;
		dispatchOn(SYS_CAN_LV, &bad, &data);
		assert(!wall_clock.source_healthy && wall_clock.last_updated_ms == 100U);
		assert(wall_clock.anchor.total_sec == anchor_sec);
	}
	dispatchOn(SYS_CAN_LV, &gps, &data);
	sys_canFrame_t bad_dlc = gps;
	bad_dlc.dlc = 7U;
	bad_dlc.rxTimeMs = 102U;
	dispatchOn(SYS_CAN_LV, &bad_dlc, &data);
	assert(!wall_clock.source_healthy && wall_clock.last_updated_ms == 100U);

	piboard_can_config_t config = verified_profile;
	config.gps.year_order = PIBOARD_CAN_ORDER_BIG_ENDIAN;
	piboard_can_init(&config);
	sys_canFrame_t big_endian = gps;
	big_endian.data[0] = 0x07;
	big_endian.data[1] = 0xE8;
	big_endian.rxTimeMs = UINT32_MAX - 3U;
	dispatchOn(SYS_CAN_LV, &big_endian, &data);
	assert(wall_clock.anchor.total_sec == anchor_sec);
	assert(sys_wallClockValid(&wall_clock, 2496U) && !sys_wallClockValid(&wall_clock, 2497U));
}

static void testWind(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);
	piboard_can_init(&verified_profile);
	sys_canFrame_t sample = wind;
	sample.rxTimeMs = UINT32_MAX - 500U;
	dispatchOn(SYS_CAN_LV, &sample, &data);
	assert(data.wind_speed.value == -2.5f && data.wind_speed.last_updated_ms == sample.rxTimeMs);
	assert(data_point_valid(&data.wind_speed, 498U));
	assert(data_point_valid(&data.wind_speed, 499U));
	assert(!data_point_valid(&data.wind_speed, 500U) && data.wind_speed.source_healthy);

	dispatchOn(SYS_CAN_LV, &wind, &data);
	sample = wind;
	sample.rxTimeMs = 101U;
	sample.data[4] = 1U;
	dispatchOn(SYS_CAN_LV, &sample, &data);
	assert(!data.wind_speed.source_healthy && data.wind_speed.last_updated_ms == 100U);
	dispatchOn(SYS_CAN_LV, &wind, &data);
	sample = wind;
	sample.dlc = 4U;
	sample.rxTimeMs = 101U;
	dispatchOn(SYS_CAN_LV, &sample, &data);
	assert(!data.wind_speed.source_healthy && data.wind_speed.last_updated_ms == 100U);

	const uint8_t invalid[][4] = {{0, 0, 0xC0, 0x7F}, {0, 0, 0x80, 0x7F}, {0, 0, 0x80, 0xFF}};
	for (size_t i = 0U; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
		dispatchOn(SYS_CAN_LV, &wind, &data);
		sample = wind;
		sample.rxTimeMs = 101U;
		for (size_t j = 0U; j < 4U; j++) {
			sample.data[j] = invalid[i][j];
		}
		dispatchOn(SYS_CAN_LV, &sample, &data);
		assert(!data.wind_speed.source_healthy && data.wind_speed.last_updated_ms == 100U);
		assert(data.wind_speed.value == -2.5f);
	}

	piboard_can_config_t config = verified_profile;
	config.wind.float_order = PIBOARD_CAN_ORDER_BIG_ENDIAN;
	config.wind.dlc = 8U;
	config.wind.fault_byte = 7U;
	config.wind.scale_to_mps = -0.5f;
	config.wind.offset_mps = 0.5f;
	piboard_can_init(&config);
	sample = (sys_canFrame_t){PIBOARD_CAN_WIND_ID, FALSE, 8U, {0x40, 0xC0, 0, 0, 0, 0, 0, 0xA0}, 200U};
	dispatchOn(SYS_CAN_LV, &sample, &data);
	assert(data_point_valid(&data.wind_speed, 200U) && data.wind_speed.value == -2.5f);
	config.wind.scale_to_mps = FLT_MAX;
	piboard_can_init(&config);
	sample.rxTimeMs = 201U;
	dispatchOn(SYS_CAN_LV, &sample, &data);
	assert(!data.wind_speed.source_healthy && data.wind_speed.last_updated_ms == 200U);
}

int main(void) {
	static const canRoute_t routes[] = {
		{PIBOARD_CAN_BUS, PIBOARD_CAN_GPS_ID, PIBOARD_CAN_EXT, piboard_can_handle_gps, 0U},
		{PIBOARD_CAN_BUS, PIBOARD_CAN_WIND_ID, PIBOARD_CAN_EXT, piboard_can_handle_wind, 0U}
	};
	can_dispatch_init(routes, sizeof(routes) / sizeof(routes[0]));
	testUnverified();
	testRouting();
	testGps();
	testWind();
	puts("piboard_can: all checks passed");
	return 0;
}
