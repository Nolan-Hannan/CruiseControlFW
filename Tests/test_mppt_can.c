/* From the repo root, run with the default current sign, then with
 * -DMPPT_CAN_OUTPUT_CURRENT_SIGN=1 or -DMPPT_CAN_OUTPUT_CURRENT_SIGN=-1:
 *   cc -std=c11 -Wall -Wextra -Werror -pedantic -ICore/Inc -ICore/Inc/SysLib \
 *      Tests/test_mppt_can.c Core/Src/mppt_can.c Core/Src/vehicle_data.c \
 *      -o /tmp/test_mppt_can && /tmp/test_mppt_can
 */
#include "mppt_can.h"

#include <assert.h>
#include <stdio.h>

int main(void) {
	vehicle_data_t data;
	vehicle_data_init(&data);

	/* Fixed wire bytes: 64 V and 2.5 A, in little-endian binary32. */
	sys_canFrame_t sample = {0x600U, FALSE, 8U, {0, 0, 0x80, 0x42, 0, 0, 0x20, 0x40}, 10U};
	mppt_can_handle(&sample, &data, 0U);
	assert(data.mppt[0].input_voltage.value == 64.0f && data.mppt[0].input_current.value == 2.5f);
	assert(data.mppt[0].input_voltage.last_updated_ms == 10U);
	assert(data_point_valid(&data.mppt[0].input_current, 1010U));
	assert(!data_point_valid(&data.mppt[0].input_current, 1011U));
	assert(!data.mppt[1].input_voltage.source_healthy);

	sample.id = 0x601U;
	sample.rxTimeMs = 20U;
#if MPPT_CAN_OUTPUT_CURRENT_SIGN == -1
	sample.data[7] = 0xC0U; /* -2.5 A on the wire is 2.5 A into the pack. */
#endif
	mppt_can_handle(&sample, &data, 0U);
	assert(data.mppt[0].output_voltage.source_healthy);
	assert(!data.mppt1_power.source_healthy); /* No status yet. */

	sys_canFrame_t status = {0x605U, FALSE, 8U, {0, 0, 0, 0, 0x80, 1, 0, 0}, 21U};
	mppt_can_handle(&status, &data, 0U);
	assert(!data.mppt1_power.source_healthy); /* A status frame does not republish power. */
	sample.rxTimeMs = 22U;
	mppt_can_handle(&sample, &data, 0U);
	assert(data.mppt[0].limit_flags == 0x80U && data.mppt[0].status_rx_time_ms == 21U);
#if MPPT_CAN_OUTPUT_CURRENT_SIGN != 0
	assert(data_point_valid(&data.mppt1_power, 22U));
	assert(data.mppt1_power.value == 160.0f && data.mppt1_power.last_updated_ms == 22U);
#else
	assert(!data.mppt1_power.source_healthy); /* The charging polarity is unverified. */
#endif

	status.id = 0x615U;
	status.rxTimeMs = 30U;
	mppt_can_handle(&status, &data, 1U);
	sample.id = 0x611U;
	sample.rxTimeMs = 31U;
	mppt_can_handle(&sample, &data, 1U);
	assert(data.mppt[0].output_voltage.last_updated_ms == 22U);
	assert(data.mppt[1].output_voltage.last_updated_ms == 31U);

	status.id = 0x605U;
	status.rxTimeMs = 32U;
	status.data[3] = 0x01U;
	mppt_can_handle(&status, &data, 0U);
	assert(data.mppt[0].error_flags == 0x01U && !data.mppt1_power.source_healthy);
#if MPPT_CAN_OUTPUT_CURRENT_SIGN != 0
	assert(data_point_valid(&data.mppt2_power, 32U));
#endif

	status.rxTimeMs = 40U;
	status.data[3] = 0U;
	mppt_can_handle(&status, &data, 0U);
	assert(!data.mppt1_power.source_healthy);
	sample.id = 0x601U;
	sample.rxTimeMs = 1000U;
	mppt_can_handle(&sample, &data, 0U);
	mppt_can_expire_status(&data, 1040U);
	assert(data.mppt[0].status_valid);
#if MPPT_CAN_OUTPUT_CURRENT_SIGN != 0
	assert(data_point_valid(&data.mppt1_power, 1040U));
#endif
	mppt_can_expire_status(&data, 1041U);
	assert(!data.mppt[0].status_valid && !data.mppt1_power.source_healthy);
	assert(data_point_valid(&data.mppt[0].output_voltage, 1041U));

	sample.dlc = 7U;
	mppt_can_handle(&sample, &data, 0U);
	assert(!data.mppt[0].output_voltage.source_healthy);
	sample.dlc = 8U;
	sample.ext = TRUE;
	mppt_can_handle(&sample, &data, 0U);
	assert(!data.mppt[0].output_voltage.source_healthy);
	sample.ext = FALSE;
	sample.data[2] = 0xC0U;
	sample.data[3] = 0x7FU; /* NaN */
	mppt_can_handle(&sample, &data, 0U);
	assert(!data.mppt[0].output_voltage.source_healthy);

	puts("mppt_can: all checks passed");
	return 0;
}
