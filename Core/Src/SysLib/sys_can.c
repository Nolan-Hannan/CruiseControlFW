/* CAN1 (LV) and CAN2 (HV) bus. */

#include "sys_can.h"
#include "sys_time.h"
#include "main.h"
#include <stddef.h>
#include <string.h>

#define RING_SIZE 32U
#define RING_MASK (RING_SIZE - 1U)
#define SLAVE_START_BANK SYS_CAN_LV_FILTER_CAPACITY
#define FILTER_BANK_COUNT (SYS_CAN_LV_FILTER_CAPACITY + SYS_CAN_HV_FILTER_CAPACITY)
#define RX_FIFO_DEPTH 3U

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

typedef struct {
	sys_canFrame_t frames[RING_SIZE];
	volatile uint8_t head;
	volatile uint8_t tail;
	volatile uint32_t dropped;
} ring_t;

static ring_t rings[SYS_CAN_BUS_COUNT];

static sys_canBus_t busOf(CAN_HandleTypeDef *hcan) {
	return hcan == &hcan1 ? SYS_CAN_LV : SYS_CAN_HV;
}

static uint8_t setDataFilter(CAN_HandleTypeDef *hcan, uint32_t bank, uint32_t id, uint8_t ext) {
	CAN_FilterTypeDef filter = {0};
	/* The 32-bit filter layout matches the receive ID register. Match IDE
	 * and RTR as well as every ID bit of the selected frame format.
	 */
	const uint32_t key = ext ? (id << CAN_RI0R_EXID_Pos) | CAN_RI0R_IDE : id << CAN_RI0R_STID_Pos;
	const uint32_t mask = CAN_RI0R_STID | CAN_RI0R_IDE | CAN_RI0R_RTR | (ext ? CAN_RI0R_EXID : 0U);

	filter.FilterIdHigh = key >> 16U;
	filter.FilterIdLow = key & 0xFFFFU;
	filter.FilterMaskIdHigh = mask >> 16U;
	filter.FilterMaskIdLow = mask & 0xFFFFU;
	filter.FilterBank = bank;
	filter.FilterMode = CAN_FILTERMODE_IDMASK;
	filter.FilterScale = CAN_FILTERSCALE_32BIT;
	filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
	filter.FilterActivation = ENABLE;
	filter.SlaveStartFilterBank = SLAVE_START_BANK;
	return HAL_CAN_ConfigFilter(hcan, &filter) == HAL_OK;
}

static uint8_t startBus(CAN_HandleTypeDef *hcan) {
	if (HAL_CAN_Start(hcan) != HAL_OK) {
		return FALSE;
	}
	return HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING |
	                                          CAN_IT_RX_FIFO1_MSG_PENDING) == HAL_OK;
}

uint8_t sys_canInit(const sys_canFilter_t *filters, size_t count) {
	CAN_HandleTypeDef *const handles[SYS_CAN_BUS_COUNT] = {&hcan1, &hcan2};
	const uint32_t end_bank[SYS_CAN_BUS_COUNT] = {SLAVE_START_BANK, FILTER_BANK_COUNT};
	uint32_t next_bank[SYS_CAN_BUS_COUNT] = {0U, SLAVE_START_BANK};

	if (filters == NULL && count != 0U) {
		return FALSE;
	}
	for (size_t i = 0U; i < count; i++) {
		const sys_canFilter_t *filter = &filters[i];
		const unsigned bus = (unsigned)filter->bus;
		if (bus >= SYS_CAN_BUS_COUNT || filter->ext > TRUE ||
		    filter->id > (filter->ext ? 0x1FFFFFFFU : 0x7FFU) || next_bank[bus] >= end_bank[bus]) {
			return FALSE;
		}
		if (!setDataFilter(handles[bus], next_bank[bus]++, filter->id, filter->ext)) {
			return FALSE;
		}
	}
	return startBus(&hcan1) && startBus(&hcan2);
}

uint8_t sys_canRead(sys_canBus_t bus, sys_canFrame_t *frame) {
	if (bus >= SYS_CAN_BUS_COUNT || frame == NULL) {
		return FALSE;
	}
	ring_t *ring = &rings[bus];
	if (ring->tail == ring->head) {
		return FALSE;
	}
	*frame = ring->frames[ring->tail];
	__DMB();
	ring->tail = (uint8_t)((ring->tail + 1U) & RING_MASK);
	return TRUE;
}

uint8_t sys_canPending(sys_canBus_t bus) {
	if (bus >= SYS_CAN_BUS_COUNT) {
		return 0U;
	}
	return (uint8_t)((rings[bus].head - rings[bus].tail) & RING_MASK);
}

uint32_t sys_canDropped(sys_canBus_t bus) {
	return bus < SYS_CAN_BUS_COUNT ? rings[bus].dropped : 0U;
}

/* All CAN interrupts share one priority, so each ring has a single producer at a time. */
static void drain(CAN_HandleTypeDef *hcan, uint32_t fifo) {
	ring_t *ring = &rings[busOf(hcan)];
	CAN_RxHeaderTypeDef rxHeader;
	uint8_t rxData[8];

	/* Bound each interrupt. The pending interrupt is raised again if more
	 * frames arrive and the FIFO is still populated when this call returns.
	 */
	for (unsigned i = 0U; i < RX_FIFO_DEPTH && HAL_CAN_GetRxFifoFillLevel(hcan, fifo) > 0U; i++) {
		if (HAL_CAN_GetRxMessage(hcan, fifo, &rxHeader, rxData) != HAL_OK) {
			break;
		}
		/* Remote requests have no payload to pass to a device decoder. */
		if (rxHeader.RTR != CAN_RTR_DATA) {
			continue;
		}
		uint8_t nextHead = (uint8_t)((ring->head + 1U) & RING_MASK);
		if (nextHead == ring->tail) {
			ring->dropped++;
			continue;
		}
		sys_canFrame_t *frame = &ring->frames[ring->head];
		frame->ext = (rxHeader.IDE == CAN_ID_EXT) ? TRUE : FALSE;
		frame->id = frame->ext ? rxHeader.ExtId : rxHeader.StdId;
		frame->dlc = (rxHeader.DLC > 8U) ? 8U : (uint8_t)rxHeader.DLC;
		memcpy(frame->data, rxData, sizeof(frame->data));
		frame->rxTimeMs = sys_getTimeMs();
		__DMB();
		ring->head = nextHead;
	}
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
	drain(hcan, CAN_RX_FIFO0);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan) {
	drain(hcan, CAN_RX_FIFO1);
}
